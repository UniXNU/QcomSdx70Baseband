/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Streaming ZIP extractor & Preboot baseband firmware stager for iOS 18/27.
 *
 * Extracts Apple's OS-resident Mav*.Release.bbfw archive into the persistent APFS
 * Preboot union backing directory:
 *   <preboot_root>/<MANIFEST_HEX>/usr/local/standalone/firmware/Baseband/<MavNN>/
 * and places the matching unsigned IM4M apticket at:
 *   <preboot_root>/<MANIFEST_HEX>/System/Library/Caches/apticket.der
 *
 * Idempotent & crash-safe: skips entries already present with matching size (fast
 * lstat on Boot #2+), inflates missing entries via streaming zlib into .partial,
 * verifies exact size and CRC-32, fsyncs, and atomically renames into place.
 */
#ifndef QCOM_BBFW_STAGE_H
#define QCOM_BBFW_STAGE_H

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include <zlib.h>

#ifdef __cplusplus
extern "C" {
#endif

struct qcom_bbfw_stage_result {
    unsigned total_entries;
    unsigned already_present;
    unsigned extracted;
    unsigned failed;
    int apticket_staged;
};

static inline uint16_t qcom_bbfw_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t qcom_bbfw_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline int qcom_bbfw_mkdir_p(const char *path, mode_t mode)
{
    char tmp[512];
    size_t len = strlen(path);
    if (!len || len >= sizeof(tmp)) return -ENAMETOOLONG;
    memcpy(tmp, path, len + 1u);
    while (len > 1u && tmp[len - 1u] == '/') tmp[--len] = '\0';
    for (size_t i = 1u; i < len; ++i) {
        if (tmp[i] == '/') {
            tmp[i] = '\0';
            if (mkdir(tmp, mode) != 0 && errno != EEXIST) return -errno;
            tmp[i] = '/';
        }
    }
    if (mkdir(tmp, mode) != 0 && errno != EEXIST) return -errno;
    return 0;
}

static inline int qcom_bbfw_safe_entry_name(const char *name, size_t len)
{
    if (!name || !len || len >= 128u) return 0;
    if (name[0] == '/' || name[len - 1u] == '/') return 0;
    for (size_t i = 0; i < len; ++i) {
        if (name[i] == '\0' || name[i] == '\\' || name[i] == '/') return 0;
        if (name[i] == '.' && i + 1u < len && name[i + 1u] == '.') return 0;
    }
    return 1;
}

static inline int qcom_bbfw_pread_exact(int fd, void *buf, size_t n, off_t off)
{
    uint8_t *dst = (uint8_t *)buf;
    size_t done = 0;
    while (done < n) {
        ssize_t r = pread(fd, dst + done, n - done, off + (off_t)done);
        if (r < 0) {
            if (errno == EINTR) continue;
            return -errno;
        }
        if (r == 0) return -EIO;
        done += (size_t)r;
    }
    return 0;
}

static inline int qcom_bbfw_write_exact(int fd, const void *buf, size_t n)
{
    const uint8_t *src = (const uint8_t *)buf;
    size_t done = 0;
    while (done < n) {
        ssize_t w = write(fd, src + done, n - done);
        if (w < 0) {
            if (errno == EINTR) continue;
            return -errno;
        }
        done += (size_t)w;
    }
    return 0;
}

static inline int qcom_bbfw_copy_file_atomic(const char *src_path, const char *dst_path)
{
    struct stat sst, dst_st;
    if (stat(src_path, &sst) != 0 || !S_ISREG(sst.st_mode) || sst.st_size <= 0) return -ENOENT;
    if (lstat(dst_path, &dst_st) == 0 && S_ISREG(dst_st.st_mode) && dst_st.st_size == sst.st_size) {
        return 0;
    }
    char partial[600];
    int pn = snprintf(partial, sizeof(partial), "%s.partial", dst_path);
    if (pn <= 0 || (size_t)pn >= sizeof(partial)) return -ENAMETOOLONG;

    int in_fd = open(src_path, O_RDONLY);
    if (in_fd < 0) return -errno;
    int out_fd = open(partial, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (out_fd < 0) {
        int e = -errno;
        close(in_fd);
        return e;
    }
    uint8_t buf[16384];
    int rc = 0;
    for (;;) {
        ssize_t r = read(in_fd, buf, sizeof(buf));
        if (r < 0) {
            if (errno == EINTR) continue;
            rc = -errno;
            break;
        }
        if (r == 0) break;
        rc = qcom_bbfw_write_exact(out_fd, buf, (size_t)r);
        if (rc != 0) break;
    }
    if (rc == 0) (void)fsync(out_fd);
    close(out_fd);
    close(in_fd);
    if (rc != 0) {
        unlink(partial);
        return rc;
    }
    if (rename(partial, dst_path) != 0) {
        int e = -errno;
        unlink(partial);
        return e;
    }
    return 1;
}

static inline int qcom_bbfw_extract_entry(int zip_fd, off_t zip_size,
                                          uint32_t lfh_off, uint16_t method,
                                          uint32_t comp_size, uint32_t uncomp_size,
                                          uint32_t expected_crc, const char *dst_path)
{
    uint8_t lfh[30];
    if ((off_t)lfh_off + 30 > zip_size) return -EIO;
    int rc = qcom_bbfw_pread_exact(zip_fd, lfh, sizeof(lfh), (off_t)lfh_off);
    if (rc != 0) return rc;
    if (qcom_bbfw_le32(lfh) != 0x04034b50u) return -EPROTO;
    const uint16_t fn_len = qcom_bbfw_le16(lfh + 26u);
    const uint16_t ex_len = qcom_bbfw_le16(lfh + 28u);
    const off_t data_off = (off_t)lfh_off + 30 + fn_len + ex_len;
    if (data_off + (off_t)comp_size > zip_size) return -EIO;
    if (method != 0u && method != 8u) return -ENOTSUP;
    if (method == 0u && comp_size != uncomp_size) return -EPROTO;

    char partial[600];
    int pn = snprintf(partial, sizeof(partial), "%s.partial", dst_path);
    if (pn <= 0 || (size_t)pn >= sizeof(partial)) return -ENAMETOOLONG;

    int out_fd = open(partial, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (out_fd < 0) return -errno;

    enum { kInBuf = 65536, kOutBuf = 131072 };
    uint8_t *in_buf = (uint8_t *)malloc(kInBuf);
    uint8_t *out_buf = (method == 8u) ? (uint8_t *)malloc(kOutBuf) : NULL;
    if (!in_buf || (method == 8u && !out_buf)) {
        free(in_buf);
        free(out_buf);
        close(out_fd);
        unlink(partial);
        return -ENOMEM;
    }

    uLong crc = crc32(0L, Z_NULL, 0);
    uint32_t total_out = 0;
    uint32_t rem_in = comp_size;
    off_t cur_off = data_off;

    if (method == 0u) {
        while (rem_in > 0u) {
            const size_t take = rem_in < kInBuf ? rem_in : kInBuf;
            rc = qcom_bbfw_pread_exact(zip_fd, in_buf, take, cur_off);
            if (rc != 0) break;
            crc = crc32(crc, in_buf, (uInt)take);
            rc = qcom_bbfw_write_exact(out_fd, in_buf, take);
            if (rc != 0) break;
            cur_off += (off_t)take;
            rem_in -= (uint32_t)take;
            total_out += (uint32_t)take;
        }
    } else {
        z_stream zs;
        memset(&zs, 0, sizeof(zs));
        if (inflateInit2(&zs, -MAX_WBITS) != Z_OK) {
            rc = -EIO;
        } else {
            int zrc = Z_OK;
            while (zrc != Z_STREAM_END) {
                if (zs.avail_in == 0u) {
                    if (rem_in == 0u) { rc = -EIO; break; }
                    const size_t take = rem_in < kInBuf ? rem_in : kInBuf;
                    rc = qcom_bbfw_pread_exact(zip_fd, in_buf, take, cur_off);
                    if (rc != 0) break;
                    cur_off += (off_t)take;
                    rem_in -= (uint32_t)take;
                    zs.next_in = in_buf;
                    zs.avail_in = (uInt)take;
                }
                zs.next_out = out_buf;
                zs.avail_out = kOutBuf;
                zrc = inflate(&zs, Z_NO_FLUSH);
                if (zrc != Z_OK && zrc != Z_STREAM_END) {
                    rc = -EPROTO;
                    break;
                }
                const size_t produced = (size_t)kOutBuf - zs.avail_out;
                if (produced > 0u) {
                    crc = crc32(crc, out_buf, (uInt)produced);
                    rc = qcom_bbfw_write_exact(out_fd, out_buf, produced);
                    if (rc != 0) break;
                    total_out += (uint32_t)produced;
                }
            }
            inflateEnd(&zs);
        }
    }

    if (rc == 0 && (total_out != uncomp_size || (uint32_t)crc != expected_crc)) {
        rc = -EPROTO;
    }
    if (rc == 0) (void)fsync(out_fd);

    free(in_buf);
    free(out_buf);
    close(out_fd);

    if (rc != 0) {
        unlink(partial);
        return rc;
    }
    if (rename(partial, dst_path) != 0) {
        rc = -errno;
        unlink(partial);
        return rc;
    }
    return 0;
}

/* Extract all top-level files from zip_path into dst_dir (skipping unchanged files by size). */
static inline int qcom_bbfw_extract_zip(const char *zip_path, const char *dst_dir,
                                        struct qcom_bbfw_stage_result *res)
{
    if (!zip_path || !dst_dir) return -EINVAL;
    if (res) memset(res, 0, sizeof(*res));

    int rc = qcom_bbfw_mkdir_p(dst_dir, 0755);
    if (rc != 0) return rc;

    int fd = open(zip_path, O_RDONLY);
    if (fd < 0) return -errno;

    struct stat st;
    if (fstat(fd, &st) != 0 || st.st_size < 22) {
        close(fd);
        return -EINVAL;
    }

    const size_t tail_len = (size_t)(st.st_size > (off_t)(65535 + 22) ? (65535 + 22) : st.st_size);
    const off_t tail_off = st.st_size - (off_t)tail_len;
    uint8_t *tail = (uint8_t *)malloc(tail_len);
    if (!tail) {
        close(fd);
        return -ENOMEM;
    }
    rc = qcom_bbfw_pread_exact(fd, tail, tail_len, tail_off);
    if (rc != 0) {
        free(tail);
        close(fd);
        return rc;
    }

    int eocd_at = -1;
    for (int i = (int)tail_len - 22; i >= 0; --i) {
        if (qcom_bbfw_le32(tail + i) == 0x06054b50u) {
            const uint16_t comment_len = qcom_bbfw_le16(tail + i + 20);
            if ((size_t)i + 22u + comment_len == tail_len) {
                eocd_at = i;
                break;
            }
        }
    }
    if (eocd_at < 0) {
        free(tail);
        close(fd);
        return -EPROTO;
    }

    const uint32_t cd_size = qcom_bbfw_le32(tail + eocd_at + 12);
    const uint32_t cd_off = qcom_bbfw_le32(tail + eocd_at + 16);
    free(tail);

    if (cd_size == 0u || (off_t)cd_off + (off_t)cd_size > st.st_size || cd_size > (8u << 20)) {
        close(fd);
        return -EPROTO;
    }
    uint8_t *cd = (uint8_t *)malloc(cd_size);
    if (!cd) {
        close(fd);
        return -ENOMEM;
    }
    rc = qcom_bbfw_pread_exact(fd, cd, cd_size, (off_t)cd_off);
    if (rc != 0) {
        free(cd);
        close(fd);
        return rc;
    }

    uint32_t pos = 0;
    while (pos + 46u <= cd_size) {
        if (qcom_bbfw_le32(cd + pos) != 0x02014b50u) break;
        const uint16_t method = qcom_bbfw_le16(cd + pos + 10u);
        const uint32_t crc = qcom_bbfw_le32(cd + pos + 16u);
        const uint32_t comp_size = qcom_bbfw_le32(cd + pos + 20u);
        const uint32_t uncomp_size = qcom_bbfw_le32(cd + pos + 24u);
        const uint16_t fn_len = qcom_bbfw_le16(cd + pos + 28u);
        const uint16_t ex_len = qcom_bbfw_le16(cd + pos + 30u);
        const uint16_t cm_len = qcom_bbfw_le16(cd + pos + 32u);
        const uint32_t lfh_off = qcom_bbfw_le32(cd + pos + 42u);
        const uint32_t rec_len = 46u + fn_len + ex_len + cm_len;
        if (pos + rec_len > cd_size) break;

        const char *name = (const char *)(cd + pos + 46u);
        if (qcom_bbfw_safe_entry_name(name, fn_len)) {
            if (res) res->total_entries++;
            char dst_path[512];
            int n = snprintf(dst_path, sizeof(dst_path), "%s/%.*s", dst_dir, (int)fn_len, name);
            if (n > 0 && (size_t)n < sizeof(dst_path)) {
                struct stat est;
                if (lstat(dst_path, &est) == 0 && S_ISREG(est.st_mode) &&
                    (uint64_t)est.st_size == (uint64_t)uncomp_size) {
                    if (res) res->already_present++;
                } else {
                    int erc = qcom_bbfw_extract_entry(fd, st.st_size, lfh_off, method,
                                                      comp_size, uncomp_size, crc, dst_path);
                    if (erc == 0) {
                        if (res) res->extracted++;
                    } else {
                        if (res) res->failed++;
                    }
                }
            } else {
                if (res) res->failed++;
            }
        }
        pos += rec_len;
    }

    free(cd);
    close(fd);
    return (res && res->failed > 0u) ? -EIO : 0;
}

/* Read 96 uppercase hex characters (48-byte SHA-384 boot-manifest-hash) from manifest_hex_path. */
static inline int qcom_bbfw_read_manifest_hex(const char *manifest_hex_path, char out_hex[97])
{
    if (!manifest_hex_path || !out_hex) return -EINVAL;
    int fd = open(manifest_hex_path, O_RDONLY);
    if (fd < 0) return -errno;
    char raw[128];
    ssize_t r = read(fd, raw, sizeof(raw) - 1u);
    close(fd);
    if (r < 96) return -EINVAL;
    raw[r] = '\0';
    unsigned n = 0;
    for (ssize_t i = 0; i < r && n < 96u; ++i) {
        char c = raw[i];
        if (c == '\n' || c == '\r' || c == ' ' || c == '\t') continue;
        if (c >= 'a' && c <= 'f') c = (char)(c - 'a' + 'A');
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'))) return -EINVAL;
        out_hex[n++] = c;
    }
    if (n != 96u) return -EINVAL;
    out_hex[96] = '\0';
    return 0;
}

/* Stage <update_dir>/<MavNN>.Release.bbfw and <apticket_src> into <preboot_root>/<MANIFEST_HEX>/... */
static inline int qcom_bbfw_stage_preboot(const char *manifest_hex_path,
                                          const char *apticket_src,
                                          const char *update_dir,
                                          const char *preboot_root,
                                          struct qcom_bbfw_stage_result *res)
{
    if (res) memset(res, 0, sizeof(*res));
    char hash_hex[97];
    int rc = qcom_bbfw_read_manifest_hex(manifest_hex_path, hash_hex);
    if (rc != 0) return rc;

    static const char *const kModels[3] = { "Mav25", "Mav24", "Mav23" };
    char zip_path[512];
    const char *model = NULL;
    for (unsigned i = 0; i < 3u; ++i) {
        int n = snprintf(zip_path, sizeof(zip_path), "%s/%s.Release.bbfw", update_dir, kModels[i]);
        if (n > 0 && (size_t)n < sizeof(zip_path) && access(zip_path, R_OK) == 0) {
            model = kModels[i];
            break;
        }
    }
    if (!model) return -ENOENT;

    char fw_dir[512];
    int fn = snprintf(fw_dir, sizeof(fw_dir), "%s/%s/usr/local/standalone/firmware/Baseband/%s",
                      preboot_root, hash_hex, model);
    if (fn <= 0 || (size_t)fn >= sizeof(fw_dir)) return -ENAMETOOLONG;

    rc = qcom_bbfw_extract_zip(zip_path, fw_dir, res);

    if (apticket_src && apticket_src[0]) {
        char cache_dir[512], ticket_dst[540];
        int cn = snprintf(cache_dir, sizeof(cache_dir), "%s/%s/System/Library/Caches", preboot_root, hash_hex);
        int tn = snprintf(ticket_dst, sizeof(ticket_dst), "%s/apticket.der", cache_dir);
        if (cn > 0 && (size_t)cn < sizeof(cache_dir) && tn > 0 && (size_t)tn < sizeof(ticket_dst)) {
            if (qcom_bbfw_mkdir_p(cache_dir, 0755) == 0) {
                int trc = qcom_bbfw_copy_file_atomic(apticket_src, ticket_dst);
                if (trc >= 0 && res) res->apticket_staged = 1;
            }
        }
    }
    return rc;
}

#ifdef __cplusplus
}
#endif

#endif /* QCOM_BBFW_STAGE_H */

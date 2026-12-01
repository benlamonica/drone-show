/*------------------------------------------------------------------------------
* test_ota.c : the Wi-Fi firmware update writer (ota_core) against a RAM flash
*
* Covers: images split into odd-sized pieces; the target's first sector stays
* erased until the end and is written last; SHA-256 mismatch, interruption,
* same or older version, and flash faults all leave nothing bootable in the
* target slot and never touch the other slot or the settings sector.
*-----------------------------------------------------------------------------*/
#include "ota_core.h"
#include "test_util.h"
#include <string.h>
#include <stdlib.h>

#define FLASH_SIZE  (2u * 1024 * 1024)
#define SLOT_A      0x2000u
#define SLOT_B      0xF2000u
#define SLOT_SIZE   (960u * 1024)
#define CFG_OFS     0x1FF000u

static uint8_t flash[FLASH_SIZE];
static int fail_program_at = -1, fail_erase_at = -1;   /* sector offset to fault */
static uint32_t erases, programs;

/* --- RAM flash ------------------------------------------------------------- */
static bool f_erase(uint32_t ofs)
{
    if ((int)ofs == fail_erase_at) return false;
    if (ofs % OTA_SECTOR || ofs + OTA_SECTOR > FLASH_SIZE) return false;
    memset(flash + ofs, 0xFF, OTA_SECTOR);
    erases++;
    return true;
}
static bool f_program(uint32_t ofs, const uint8_t *d)
{
    if ((int)ofs == fail_program_at) return false;
    for (uint32_t i = 0; i < OTA_SECTOR; i++) flash[ofs + i] &= d[i];   /* NOR: 1 -> 0 only */
    programs++;
    return true;
}
static const uint8_t *f_read(uint32_t ofs) { return flash + ofs; }

/* --- SHA-256 (FIPS 180-4), small and slow is fine here ----------------------- */
static const uint32_t K[64] = {
    0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
    0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
    0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
    0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
    0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
    0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
    0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
    0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2 };
typedef struct { uint32_t h[8]; uint8_t buf[64]; uint64_t len; uint32_t n; } sha_t;
#define ROR(x, k) (((x) >> (k)) | ((x) << (32 - (k))))
static void sha_block(sha_t *s, const uint8_t *p)
{
    uint32_t w[64], a, b, c, d, e, f, g, h;
    for (int i = 0; i < 16; i++) w[i] = (uint32_t)p[4*i] << 24 | p[4*i+1] << 16 | p[4*i+2] << 8 | p[4*i+3];
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = ROR(w[i-15], 7) ^ ROR(w[i-15], 18) ^ (w[i-15] >> 3);
        uint32_t s1 = ROR(w[i-2], 17) ^ ROR(w[i-2], 19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    a = s->h[0]; b = s->h[1]; c = s->h[2]; d = s->h[3]; e = s->h[4]; f = s->h[5]; g = s->h[6]; h = s->h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t t1 = h + (ROR(e, 6) ^ ROR(e, 11) ^ ROR(e, 25)) + ((e & f) ^ (~e & g)) + K[i] + w[i];
        uint32_t t2 = (ROR(a, 2) ^ ROR(a, 13) ^ ROR(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
        h = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    s->h[0] += a; s->h[1] += b; s->h[2] += c; s->h[3] += d; s->h[4] += e; s->h[5] += f; s->h[6] += g; s->h[7] += h;
}
static void sha_init(sha_t *s)
{
    static const uint32_t H0[8] = { 0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19 };
    memcpy(s->h, H0, sizeof(H0)); s->len = 0; s->n = 0;
}
static void sha_upd(sha_t *s, const uint8_t *d, uint32_t n)
{
    s->len += n;
    while (n--) { s->buf[s->n++] = *d++; if (s->n == 64) { sha_block(s, s->buf); s->n = 0; } }
}
static void sha_fin(sha_t *s, uint8_t out[32])
{
    uint64_t bits = s->len * 8;
    uint8_t pad = 0x80, z = 0;
    sha_upd(s, &pad, 1);
    while (s->n != 56) sha_upd(s, &z, 1);
    for (int i = 7; i >= 0; i--) { uint8_t b = (uint8_t)(bits >> (8 * i)); sha_upd(s, &b, 1); }
    for (int i = 0; i < 8; i++) { out[4*i] = s->h[i] >> 24; out[4*i+1] = s->h[i] >> 16; out[4*i+2] = s->h[i] >> 8; out[4*i+3] = s->h[i]; }
}
static sha_t hs;
static bool h_begin(void) { sha_init(&hs); return true; }
static void h_update(const uint8_t *d, uint32_t n) { sha_upd(&hs, d, n); }
static void h_end(uint8_t out[32]) { sha_fin(&hs, out); }
static void sha_of(const uint8_t *d, uint32_t n, uint8_t out[32]) { sha_t s; sha_init(&s); sha_upd(&s, d, n); sha_fin(&s, out); }

static const ota_ops_t OPS = { f_erase, f_program, f_read, h_begin, h_update, h_end };

/* --- test images ----------------------------------------------------------------- */
/* An image whose first sector carries a picobin block with a VERSION item,
 * like the SDK's embedded block, followed by pseudo-random data. */
static uint8_t *make_image(uint32_t size, uint32_t version, uint32_t seed)
{
    uint8_t *img = malloc(size);
    uint32_t x = seed;
    for (uint32_t i = 0; i < size; i++) { x = x * 1103515245u + 12345u; img[i] = (uint8_t)(x >> 16); }
    uint32_t blk[] = { 0xffffded3u, 0x00000248u, version, 0x000004ffu, 0, 0xab123579u };
    memcpy(img + 0x138, blk, sizeof(blk));
    return img;
}

static uint32_t consumed_total;
static void on_consumed(uint32_t n) { consumed_total += n; }

static ota_core_t core;

/* Feed the image in pieces of `piece` bytes (1460 = one TCP segment), polling
 * like the main loop does. Stops after `stop_after` bytes if nonzero. */
static bool run(const uint8_t *img, uint32_t size, uint32_t slot, uint32_t running, bool down,
                const uint8_t *sha, uint32_t piece, uint32_t stop_after)
{
    uint32_t sent = 0;
    memset(&core, 0, sizeof(core));
    consumed_total = 0;
    if (ota_core_begin(&core, &OPS, slot, SLOT_SIZE, size, sha, running, down)) return false;
    while (core.state == OTA_RECEIVING) {
        /* the network may only have TCP_WND unconsumed bytes outstanding */
        while (sent < size && sent - consumed_total < 8 * 1460) {
            uint32_t n = piece;
            if (n > size - sent) n = size - sent;
            if (sent - consumed_total + n > 8 * 1460) n = 8 * 1460 - (sent - consumed_total);
            if (stop_after && sent + n > stop_after) { n = stop_after - sent; }
            ota_core_data(&core, img + sent, n);
            sent += n;
            if (stop_after && sent >= stop_after) { ota_core_abort(&core); break; }
        }
        if (ota_core_poll(&core, on_consumed)) return true;
    }
    return core.state == OTA_DONE;
}

static bool slot_matches(uint32_t slot, const uint8_t *img, uint32_t size)
{
    return memcmp(flash + slot, img, size) == 0;
}
static bool first_erased(uint32_t slot)
{
    for (uint32_t i = 0; i < OTA_SECTOR; i++) if (flash[slot + i] != 0xFF) return false;
    return true;
}

int main(void)
{
    uint8_t sha[32], cfgsnap[OTA_SECTOR];
    uint32_t v1 = (7u << 16) | 100, v2 = (7u << 16) | 200, v0 = (7u << 16) | 50, ver;

    /* slot A holds the running image, the settings sector something recognisable */
    memset(flash, 0xFF, sizeof(flash));
    uint8_t *running = make_image(300000, v1, 1);
    memcpy(flash + SLOT_A, running, 300000);
    for (int i = 0; i < OTA_SECTOR; i++) flash[CFG_OFS + i] = (uint8_t)i;
    memcpy(cfgsnap, flash + CFG_OFS, OTA_SECTOR);

    TEST_BEGIN("image version from the embedded block");
    CHECK(ota_image_version(running, 300000, &ver) && ver == v1, "version item found (0x%x)", ver);
    uint8_t junk[8192];
    memset(junk, 0x5A, sizeof(junk));
    CHECK(!ota_image_version(junk, sizeof(junk), &ver), "no block: not an image");

    TEST_BEGIN("good update into slot B, in TCP-sized pieces");
    uint32_t sizes[] = { 300000, 4096, 4097, 8191, 405920 };
    for (unsigned k = 0; k < sizeof(sizes) / sizeof(sizes[0]); k++) {
        uint32_t n = sizes[k];
        uint8_t *img = make_image(n, v2, 10 + k);
        sha_of(img, n, sha);
        memset(flash + SLOT_B, 0x00, SLOT_SIZE);            /* old contents: anything */
        bool ok = run(img, n, SLOT_B, v1, false, sha, 1460, 0);
        CHECK(ok && slot_matches(SLOT_B, img, n), "%u bytes written and verified", n);
        CHECK(consumed_total == n, "every byte acknowledged once (%u)", consumed_total);
        free(img);
    }
    CHECK(slot_matches(SLOT_A, running, 300000), "running slot untouched");
    CHECK(!memcmp(flash + CFG_OFS, cfgsnap, OTA_SECTOR), "settings sector untouched");

    TEST_BEGIN("odd piece sizes");
    uint8_t *img = make_image(123457, v2, 77);
    sha_of(img, 123457, sha);
    CHECK(run(img, 123457, SLOT_B, v1, false, sha, 1, 0) && slot_matches(SLOT_B, img, 123457), "1-byte pieces");
    CHECK(run(img, 123457, SLOT_B, v1, false, sha, 5000, 0) && slot_matches(SLOT_B, img, 123457), "5000-byte pieces");

    TEST_BEGIN("failures leave nothing bootable");
    uint8_t bad[32];
    memcpy(bad, sha, 32);
    bad[0] ^= 1;
    CHECK(!run(img, 123457, SLOT_B, v1, false, bad, 1460, 0) && first_erased(SLOT_B),
          "SHA-256 mismatch: %s", core.message);
    CHECK(!run(img, 123457, SLOT_B, v1, false, sha, 1460, 60000) && first_erased(SLOT_B),
          "interrupted at 60000 bytes: %s", core.message);
    CHECK(!run(img, 123457, SLOT_B, v2, false, sha, 1460, 0) && first_erased(SLOT_B),
          "same version refused: %s", core.message);
    free(img);
    img = make_image(123457, v0, 78);
    sha_of(img, 123457, sha);
    CHECK(!run(img, 123457, SLOT_B, v1, false, sha, 1460, 0) && first_erased(SLOT_B),
          "older version refused: %s", core.message);
    CHECK(run(img, 123457, SLOT_B, v1, true, sha, 1460, 0) && slot_matches(SLOT_B, img, 123457),
          "older version accepted with downgrade allowed");
    free(img);
    img = make_image(123457, v2, 79);
    sha_of(img, 123457, sha);
    fail_program_at = SLOT_B + 5 * OTA_SECTOR;
    CHECK(!run(img, 123457, SLOT_B, v1, false, sha, 1460, 0) && first_erased(SLOT_B),
          "flash write fault mid-image: %s", core.message);
    fail_program_at = SLOT_B;
    CHECK(!run(img, 123457, SLOT_B, v1, false, sha, 1460, 0) && first_erased(SLOT_B),
          "flash write fault on the first sector: %s", core.message);
    fail_program_at = -1;
    fail_erase_at = SLOT_B;
    CHECK(!run(img, 123457, SLOT_B, v1, false, sha, 1460, 0), "erase fault at start: %s", core.message);
    fail_erase_at = -1;
    CHECK(!run(junk, sizeof(junk), SLOT_B, v1, false, (sha_of(junk, sizeof(junk), sha), sha), 1460, 0) &&
          first_erased(SLOT_B), "not an image: %s", core.message);
    memset(&core, 0, sizeof(core));
    CHECK(ota_core_begin(&core, &OPS, SLOT_B, SLOT_SIZE, SLOT_SIZE + 1, sha, v1, false) != NULL,
          "too big for the slot: refused");
    CHECK(slot_matches(SLOT_A, running, 300000), "running slot still untouched");
    CHECK(!memcmp(flash + CFG_OFS, cfgsnap, OTA_SECTOR), "settings sector still untouched");

    TEST_BEGIN("first sector is written last");
    /* Interrupt after most of the image: everything but sector 0 may be on
     * flash, but sector 0 must still be erased. */
    sha_of(img, 123457, sha);
    erases = programs = 0;
    run(img, 123457, SLOT_B, v1, false, sha, 1460, 120000);
    CHECK(first_erased(SLOT_B) && programs > 20, "after %u sector writes, sector 0 still blank", programs);
    free(img);
    free(running);

    TEST_SUMMARY();
    return g_tests_failed ? 1 : 0;
}

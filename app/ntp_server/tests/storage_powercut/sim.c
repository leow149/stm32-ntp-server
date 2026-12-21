/* SPDX-License-Identifier: Apache-2.0 */
/* Simulated STM32H7 flash: 32-byte ECC words, write only to erased words, an interrupted
 * write or erase leaves unreadable words. A "power cut" at flash step N ends the process.
 */
#include "stub.h"
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include "storage.h"
int verbose, running_slot = 0;
static bool confirmed = true;
#define W 32u
static const size_t sizes[3] = {128u*1024u, 384u*1024u, 384u*1024u};
static struct flash_area areas[3];
struct shm { uint8_t mem[3][384u*1024u]; uint8_t bad[3][384u*1024u/W]; long ops, cut_at; int erase_mode; };
static struct shm *F;
static void step(int a, uint32_t word, int kind)
{
	if (F->cut_at >= 0 && F->ops == F->cut_at) {
		if (kind == 0) F->bad[a][word] = 1;              /* torn word */
		else { /* torn erase of the 128K sector starting at word */
			for (uint32_t i = 0; i < 128u*1024u/W; i++) {
				if (F->erase_mode == 0) { if (i < 1000) { memset(&F->mem[a][(word+i)*W],0xFF,W); F->bad[a][word+i]=0; } }
				else F->bad[a][word+i] = (i % 7) == 0;
			}
		}
		_exit(42);
	}
	F->ops++;
}
int flash_area_open(uint8_t id, const struct flash_area **fa) { areas[id].id=id; areas[id].fa_size=sizes[id]; *fa=&areas[id]; return 0; }
void flash_area_close(const struct flash_area *fa) { (void)fa; }
int flash_area_read(const struct flash_area *fa, uint32_t off, void *d, size_t n)
{
	for (uint32_t w = off / W; w * W < off + n; w++) if (F->bad[fa->id][w]) return -5;
	memcpy(d, &F->mem[fa->id][off], n); return 0;
}
int flash_area_write(const struct flash_area *fa, uint32_t off, const void *d, size_t n)
{
	if (off % W || n % W) { printf("UNALIGNED write %u %zu\n", off, n); exit(3); }
	for (uint32_t w = off / W; w * W < off + n; w++) {
		for (uint32_t i = 0; i < W; i++) if (F->mem[fa->id][w*W+i] != 0xFF || F->bad[fa->id][w]) { printf("WRITE TO PROGRAMMED WORD area %d off %u\n", fa->id, w*W); exit(4); }
		step(fa->id, w, 0);
		memcpy(&F->mem[fa->id][w*W], (const uint8_t *)d + (w*W - off), W);
	}
	return 0;
}
int flash_area_erase(const struct flash_area *fa, uint32_t off, size_t n)
{
	if (off % (128u*1024u) || n != 128u*1024u) { printf("BAD ERASE\n"); exit(5); }
	step(fa->id, off / W, 1);
	memset(&F->mem[fa->id][off], 0xFF, n); memset(&F->bad[fa->id][off/W], 0, n/W); return 0;
}
bool boot_is_img_confirmed(void) { return confirmed; }
int sys_csrand_get(void *d, size_t n) { for (size_t i=0;i<n;i++) ((uint8_t*)d)[i]=rand(); return 0; }
uint32_t crc32_ieee(const uint8_t *d, size_t n) { uint32_t c=~0u; while(n--){c^=*d++; for(int k=0;k<8;k++) c=(c>>1)^(0xEDB88320u&-(c&1));} return ~c; }

#include "storage.c"

/* ---- test ---- */
static uint8_t iid0[16];
static void mkslot(int a, uint32_t img)
{
	uint32_t h[4] = {0x96f3b83dU, 0, 0x200, img};
	memset(F->mem[a], 0xFF, sizeof(F->mem[a])); memset(F->bad[a],0,sizeof(F->bad[a]));
	memcpy(F->mem[a], h, sizeof(h)); memset(F->mem[a]+32, 0x5A, img);
	static const uint8_t m[16] = {0x77,0xc2,0x95,0xf3,0x60,0xd2,0xef,0x7f,0x35,0x52,0x50,0x0f,0x2c,0xb6,0x79,0x80};
	memcpy(F->mem[a] + 384u*1024u - 16, m, 16);
	F->mem[a][384u*1024u - 48] = 0x01; /* image_ok */
}
static void rec_of(uint8_t *d, uint8_t t, uint32_t v) { memset(d, t, STORAGE_DATA_LEN); memcpy(d, &v, 4); }
static uint32_t val_of(const uint8_t *d) { uint32_t v; memcpy(&v,d,4); return v; }
/* old layout: IID, nrec records, one blob at 32K */
static void mkstorage_old(int nrec, bool blob)
{
	const struct flash_area *fa; flash_area_open(0,&fa);
	memset(F->mem[0],0xFF,sizeof(F->mem[0])); memset(F->bad[0],0,sizeof(F->bad[0]));
	struct iid_rec ir = {.magic=IID_MAGIC, .magic_inv=~IID_MAGIC}; memcpy(ir.secret, iid0, 16);
	memcpy(F->mem[0], &ir, 32);
	for (int i = 0; i < nrec; i++) {
		struct rec r = {.magic=REC_MAGIC, .type=(uint8_t)(1 + i%2)}; rec_of(r.data, r.type, i);
		r.crc = rec_crc(&r); memcpy(F->mem[0] + 32 + 32*i, &r, 32);
	}
	if (blob) memset(F->mem[0] + 32*1024, 0x42, 3000); /* old blob bytes */
}
/* run fn in a child ("one boot"); returns exit status */
static int boot(void (*fn)(void), long cut)
{
	F->ops = 0; F->cut_at = cut;
	pid_t p = fork();
	if (p == 0) { fn(); _exit(0); }
	int st; waitpid(p, &st, 0); return WEXITSTATUS(st);
}
static uint32_t expect_pos_old, expect_pos_new, expect_tc;
static int failures;
static void b_check(void)
{
	uint8_t s[16], d[STORAGE_DATA_LEN];
	if (storage_iid_get(s, 16) != 0 || memcmp(s, iid0, 16)) { printf("  FAIL: IID changed/lost\n"); _exit(10); }
	if (storage_get(STORAGE_POS, d) != 0) { printf("  FAIL: position lost\n"); _exit(11); }
	uint32_t v = val_of(d);
	if (v != expect_pos_old && v != expect_pos_new) { printf("  FAIL: position %u (want %u or %u)\n", v, expect_pos_old, expect_pos_new); _exit(12); }
	if (storage_get(STORAGE_TEMPCO, d) != 0 || val_of(d) != expect_tc) { printf("  FAIL: tempco lost\n"); _exit(13); }
	/* the other slot's trailer magic must be intact */
	int other = running_slot ? 1 : 2;
	if (F->mem[other][384u*1024u-16] != 0x77 || F->mem[other][384u*1024u-48] != 0x01) { _exit(14); }
	/* and the log must still accept writes afterwards */
	uint8_t n[STORAGE_DATA_LEN]; rec_of(n, 2, expect_tc);
	if (storage_put(STORAGE_TEMPCO, n) != 0) { printf("  FAIL: put after recovery\n"); _exit(15); }
	_exit(0);
}
static void b_put_pos(void)
{
	uint8_t s[16], d[STORAGE_DATA_LEN];
	storage_iid_get(s, 16); rec_of(d, 1, expect_pos_new); storage_put(STORAGE_POS, d);
}
static void b_blob(void)
{
	static uint8_t buf[4096]; uint8_t s[16];
	storage_iid_get(s, 16);
	for (int i = 0; i < 60; i++) { memset(buf, i, 2900); if (storage_blob_put(buf, 2900, sizeof(buf))) { printf("  blob put failed %d\n", i); _exit(20); } }
	size_t len; if (storage_blob_get(buf, sizeof(buf), &len) || len != 2900 || buf[0] != 59) { printf("  blob get wrong\n"); _exit(21); }
}
static void b_blob_after(void) { static uint8_t b[64]; uint8_t s[16]; storage_iid_get(s,16); printf("  blob put with the idle slot's trailer lost: %d\n", storage_blob_put(b, 40, 64)); }
static void b_blob_get(void) { static uint8_t buf[4096]; size_t len; int r = storage_blob_get(buf, sizeof(buf), &len); printf("  blob get after reboot: %d len %zu first %u\n", r, len, buf[0]); }
static void b_unconfirmed(void)
{
	confirmed = false; uint8_t s[16], d[STORAGE_DATA_LEN];
	storage_iid_get(s, 16); rec_of(d, 1, expect_pos_new);
	int r = storage_put(STORAGE_POS, d); printf("  unconfirmed full-log put: %d (want -EBUSY=%d)\n", r, -EBUSY);
	r = storage_blob_put(memset((uint8_t[64]){0},1,64), 40, 64); printf("  unconfirmed blob put: %d (want -EACCES=%d)\n", r, -EACCES);
}

static int sweep(const char *name, void (*setup)(void), void (*fn)(void))
{
	int bad = 0, notes = 0; long n;
	setup(); F->cut_at = -1; int st = boot(fn, -1); long total = F->ops;
	printf("%s: %ld flash steps without a cut (exit %d)\n", name, total, st);
	for (int em = 0; em < 2; em++) for (n = 0; n < total; n++) {
		setup(); F->erase_mode = em;
		st = boot(fn, n);
		int c = boot(b_check, -1);
		if (c == 14) { notes++; continue; }
		if (c != 0) { bad++; printf("  cut at step %ld (erase mode %d): check exit %d\n", n, em, c); }
	}
	printf("  %s: %d bad, %d idle-slot trailer losses, of %ld cut points x 2 erase modes\n", name, bad, notes, total);
	return bad;
}
static void setup_full(void) { mkslot(1, 230*1024); mkslot(2, 236*1024); mkstorage_old(4095, false); expect_pos_old = 4094; expect_tc = 4093; expect_pos_new = 777777; }
static void setup_migr(void) { mkslot(1, 230*1024); mkslot(2, 236*1024); mkstorage_old(20, true); expect_pos_old = 18; expect_tc = 19; expect_pos_new = 555; }
static void setup_scr(void) { mkslot(1, 230*1024); mkslot(2, 236*1024); mkstorage_old(20, false); expect_pos_old = 18; expect_tc = 19; expect_pos_new = 18; }

int main(void)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	F = mmap(NULL, sizeof(*F), PROT_READ|PROT_WRITE, MAP_SHARED|MAP_ANONYMOUS, -1, 0);
	for (int i=0;i<16;i++) iid0[i]=0xA0+i;
	int bad = 0;
	bad += sweep("compaction of a full log", setup_full, b_put_pos);
	bad += sweep("migration of the old layout", setup_migr, b_put_pos);
	bad += sweep("scratch log filling up (blobs)", setup_scr, b_blob);
	setup_scr(); boot(b_blob, -1); boot(b_blob_get, -1);
	setup_full(); boot(b_unconfirmed, -1); printf("  data after unconfirmed attempt: check exit %d\n", boot(b_check, -1));
	setup_scr(); memset(F->mem[2] + 384u*1024u - 1024, 0xFF, 1024); boot(b_blob_after, -1);
	/* idle slot erased by an update: blob put refused */
	setup_scr(); memset(F->mem[2], 0xFF, sizeof(F->mem[2]));
	verbose = 1; boot(b_blob, -1); verbose = 0;
	printf("TOTAL BAD: %d\n", bad + failures);
	return 0;
}

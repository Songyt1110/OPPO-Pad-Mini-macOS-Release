// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * switch.efi - picks macOS or Android for the OPPO Pad Mini dual boot.
 * First entry in the GBL boot list. It starts macOS, or simply returns, and GBL
 * then starts the next entry (Android) exactly as it does today.
 * It never writes to storage. Anything unexpected -> return -> Android.
 */
typedef unsigned char U8; typedef unsigned short U16; typedef unsigned int U32; typedef unsigned long long U64;
typedef U64 STATUS; typedef void *HANDLE; typedef U16 CH;
typedef struct { U32 a; U16 b, c; U8 d[8]; } GUID;
typedef struct { U64 sig; U32 rev, size, crc, res; } HDR;
typedef struct CONOUT { void *Reset; STATUS (*OutputString)(struct CONOUT *, const CH *); } CONOUT;
typedef struct {
  HDR h; void *tpl[2]; void *mem[3];
  STATUS (*AllocatePool)(U32, U64, void **); STATUS (*FreePool)(void *);
  void *ev[6]; void *prot[3];
  STATUS (*HandleProtocol)(HANDLE, const GUID *, void **);
  void *r0, *reg, *locH, *locD, *cfg;
  STATUS (*LoadImage)(U8, HANDLE, void *, void *, U64, HANDLE *);
  STATUS (*StartImage)(HANDLE, U64 *, CH **);
  void *Exit, *Unload, *EBS, *mono;
  STATUS (*Stall)(U64);
  void *wd, *con, *dis, *openP, *closeP, *openI, *pph, *lhb;
  STATUS (*LocateProtocol)(const GUID *, void *, void **);
} BS;
typedef struct { HDR h; CH *vendor; U32 rev; HANDLE inH; void *in; HANDLE outH; CONOUT *out; HANDLE errH; CONOUT *err; void *rt; BS *bs; } ST;
typedef struct { U32 rev; HANDLE parent; ST *st; HANDLE dev; void *path, *res; U32 optSize; const CH *opt; } LOADED;
typedef struct RST { U64 rev; STATUS (*Get)(struct RST *, U32 *, CH *, U32 *); STATUS (*Clear)(struct RST *); } RST;
typedef struct { U64 rev; void *chg, *bat, *volt; STATUS (*IsOffMode)(U8 *); void *ok; } CHG;

static const GUID gLoaded = {0x5B1B31A1, 0x9562, 0x11d2, {0x8E,0x3F,0x00,0xA0,0xC9,0x69,0x72,0x3B}};
static const GUID gPath   = {0x09576e91, 0x6d3f, 0x11d2, {0x8e,0x39,0x00,0xa0,0xc9,0x69,0x72,0x3b}};
static const GUID gRst    = {0xA022155A, 0x4828, 0x4535, {0xA4,0x99,0x11,0xF1,0x52,0x40,0xB9,0x1B}};
static const GUID gChg    = {0x6edc8a6d, 0x2663, 0x43cd, {0x90,0xff,0x46,0x21,0xff,0xd1,0x0d,0xf5}};
static const CH kMac[] = L"\\EFI\\UniXNU\\UniXNU.efi";
#define REASON_FASTBOOT 0x3d  /* written by the macOS "GBL Fastboot" button */
#define REASON_ANDROID  0x3e  /* macOS "restart / switch system" button; also every ordinary Android restart */
#define REASON_MACOS    0x03  /* Android "reboot rtc", used by our Android tile to ask for macOS */

static void say(ST *st, const CH *t) { if (st->out) st->out->OutputString(st->out, t); }
static void hex(ST *st, U32 v) {
  CH b[11]; b[0] = '0'; b[1] = 'x';
  for (int i = 0; i < 8; i++) { U32 n = (v >> (28 - 4 * i)) & 15; b[2 + i] = (CH)(n < 10 ? '0' + n : 'a' + n - 10); }
  b[10] = 0; say(st, b);
}
static void copy(U8 *d, const U8 *s, U64 n) { for (U64 i = 0; i < n; i++) ((volatile U8 *)d)[i] = s[i]; }

static STATUS start_macos(HANDLE self, ST *st, HANDLE dev) {
  U8 *dp = 0, *np = 0; U64 n = 0; HANDLE img = 0; STATUS r;
  if ((r = st->bs->HandleProtocol(dev, &gPath, (void **)&dp)) || !dp) return r ? r : 1;
  while (dp[n] != 0x7f) { U16 l = (U16)(dp[n + 2] | dp[n + 3] << 8); if (l < 4 || n + l > 2048) return 1; n += l; }
  if ((r = st->bs->AllocatePool(4, n + 4 + sizeof kMac + 4, (void **)&np))) return r;
  copy(np, dp, n);
  np[n] = 4; np[n + 1] = 4; np[n + 2] = (U8)(4 + sizeof kMac); np[n + 3] = 0;
  copy(np + n + 4, (const U8 *)kMac, sizeof kMac);
  U8 *e = np + n + 4 + sizeof kMac; e[0] = 0x7f; e[1] = 0xff; e[2] = 4; e[3] = 0;
  r = st->bs->LoadImage(0, self, np, 0, 0, &img);
  st->bs->FreePool(np);
  return r ? r : st->bs->StartImage(img, 0, 0);
}

STATUS efi_main(HANDLE self, ST *st) {
  LOADED *me = 0; RST *rst = 0; CHG *chg = 0; U32 reason = 0; U8 off = 0;
  STATUS haveReason, haveCharge = 1;
  if (st->bs->HandleProtocol(self, &gLoaded, (void **)&me) || !me) return 0;
  haveReason = st->bs->LocateProtocol(&gRst, 0, (void **)&rst);
  if (!haveReason && rst) haveReason = rst->Get(rst, &reason, 0, 0);
  if (!st->bs->LocateProtocol(&gChg, 0, (void **)&chg) && chg && chg->IsOffMode) haveCharge = chg->IsOffMode(&off);

  if (me->opt && me->optSize >= 2 && me->opt[0] == 'c') {  /* "check": report only, change nothing */
    say(st, L"\r\nSwitch check\r\n  restart reason: "); hex(st, reason); say(st, haveReason ? L" (unreadable)" : L" (ok)");
    say(st, L"\r\n  charging while off: "); hex(st, off); say(st, haveCharge ? L" (unreadable)" : L" (ok)");
    say(st, L"\r\n"); st->bs->Stall(8000000); return 0;
  }
  if (haveReason || !rst) { say(st, L"Switch: reason unreadable, Android\r\n"); return 0; }
  if (reason == REASON_ANDROID || reason == REASON_FASTBOOT) { rst->Clear(rst); say(st, L"Switch: Android\r\n"); return 0; }
  if (reason == REASON_MACOS) { rst->Clear(rst); say(st, L"Switch: macOS\r\n"); start_macos(self, st, me->dev); say(st, L"Switch: macOS did not start, Android\r\n"); return 0; }
  if (reason) { say(st, L"Switch: Android, reason "); hex(st, reason); say(st, L"\r\n"); return 0; }
  if (!haveCharge && off) { say(st, L"Switch: charging\r\n"); return 0; }
  say(st, L"Switch: macOS\r\n");
  start_macos(self, st, me->dev);
  say(st, L"Switch: macOS did not start, Android\r\n");
  return 0;
}

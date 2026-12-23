// SPDX-License-Identifier: BSD-2-Clause-Patent
// opd-display-rate [hz]: lists the built-in display's refresh rates at its present size, or picks one for good.
// macOS composes at most 120 frames a second; on the panel's 144 Hz every fifth frame is then shown twice and motion judders. 120 Hz is even.
// clang -O2 -Wall -o opd-display-rate opd-display-rate.c -framework CoreGraphics -framework CoreFoundation
#include <CoreGraphics/CoreGraphics.h>
#include <stdio.h>
#include <stdlib.h>
int main(int argc, char **argv) {
    const double want = argc > 1 ? atof(argv[1]) : 0;
    const CGDirectDisplayID d = CGMainDisplayID();
    CGDisplayModeRef now = CGDisplayCopyDisplayMode(d);
    if (!now) { fprintf(stderr, "no display\n"); return 1; }
    const void *k[] = {kCGDisplayShowDuplicateLowResolutionModes}, *v[] = {kCFBooleanTrue};
    CFDictionaryRef o = CFDictionaryCreate(NULL, k, v, 1, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    CFArrayRef all = CGDisplayCopyAllDisplayModes(d, o);
    printf("now %zux%zu (%zux%zu pixels) %.0f Hz\n", CGDisplayModeGetWidth(now), CGDisplayModeGetHeight(now), CGDisplayModeGetPixelWidth(now), CGDisplayModeGetPixelHeight(now),
           CGDisplayModeGetRefreshRate(now));
    CGDisplayModeRef pick = NULL;
    for (CFIndex i = 0; all && i < CFArrayGetCount(all); ++i) {
        CGDisplayModeRef m = (CGDisplayModeRef)CFArrayGetValueAtIndex(all, i);
        if (CGDisplayModeGetWidth(m) != CGDisplayModeGetWidth(now) || CGDisplayModeGetHeight(m) != CGDisplayModeGetHeight(now) ||
            CGDisplayModeGetPixelWidth(m) != CGDisplayModeGetPixelWidth(now) || !CGDisplayModeIsUsableForDesktopGUI(m)) continue;
        const double hz = CGDisplayModeGetRefreshRate(m);
        if (want == 0) printf("  %.0f Hz\n", hz);
        else if (hz > want - 0.6 && hz < want + 0.6) pick = m;
    }
    if (want == 0) return 0;
    if (!pick) { fprintf(stderr, "no %.0f Hz at this size\n", want); return 1; }
    CGDisplayConfigRef c;
    if (CGBeginDisplayConfiguration(&c) != kCGErrorSuccess) return 1;
    CGError e = CGConfigureDisplayWithDisplayMode(c, d, pick, NULL);
    if (e == kCGErrorSuccess) e = CGCompleteDisplayConfiguration(c, kCGConfigurePermanently); else CGCancelDisplayConfiguration(c);
    printf("%.0f Hz: %s (%d)\n", want, e == kCGErrorSuccess ? "set for good" : "refused", e);
    return e != kCGErrorSuccess;
}

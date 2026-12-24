// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of the display's colour matrix (board/opd2515/package/Opd2515Colour.h).
#include "../board/opd2515/package/Opd2515Colour.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

using namespace opd2515_colour;

// The expected value comes from the C library's pow(), not from the table under test.
static double coded(double lin) { return pow(lin, 1.0 / 2.2); }

static void testEncode() {
    assert(encode(0u) == 0u && encode(kOne) == kOne && encode(kOne * 2u) == kOne);
    uint32_t before = 0u;
    for (uint32_t x = 1u; x <= kOne; ++x) {
        const uint32_t y = encode(x);
        assert(y >= before);   // never a step back
        before = y;
        if (x >= kOne / 100u) assert(fabs(y / 32768.0 - coded(x / 32768.0)) < 0.006);
    }
}

static void testMatrix() {
    const int32_t one = 1 << 16;
    const int32_t same3[3][3] = {{one, 0, 0}, {0, one, 0}, {0, 0, one}};
    assert(neutral(fromMatrix(same3)));
    // A warm white: red stays, green 0.74, blue 0.42 of the light. Greys must come out in exactly that ratio.
    const int32_t warm[3][3] = {{one, 0, 0}, {0, one * 74 / 100, 0}, {0, 0, one * 42 / 100}};
    const Gains w = fromMatrix(warm);
    assert(w.r == kOne);
    assert(fabs(pow(w.g / 32768.0, 2.2) - 0.74) < 0.01 && fabs(pow(w.b / 32768.0, 2.2) - 0.42) < 0.01);
    // Crosstalk counts by its sum: the white point is right.
    const int32_t cross[3][3] = {{one * 90 / 100, one / 10, 0}, {0, one, 0}, {-one / 10, 0, one * 60 / 100}};
    const Gains c = fromMatrix(cross);
    assert(c.r >= kOne - 8u && c.g == kOne && fabs(pow(c.b / 32768.0, 2.2) - 0.5) < 0.01);
    const int32_t black[3][3] = {};
    assert(dimmed(fromMatrix(black), 0u).r == kFloor);   // a wrong matrix cannot blacken the screen
}

static void testPlausible() {
    int64_t m[9] = {1LL << 32, 0, 0, 0, 1LL << 32, 0, 0, 0, 1LL << 32};
    assert(plausible(m));
    m[1] = -(1LL << 30);
    assert(plausible(m));
    m[8] = 5LL << 32;
    assert(!plausible(m));
    m[8] = -1;
    assert(!plausible(m));
    m[8] = 1LL << 32; m[2] = 1LL << 32;
    assert(!plausible(m));
}

static void testDim() {
    const Gains g = {kOne, kOne / 2u, kOne};
    assert(same(dimmed(g, 0u), g) && same(dimmed(g, 100u), g) && same(dimmed(g, 250u), g));
    const Gains d = dimmed(g, 50u);
    assert(fabs(pow(d.r / 32768.0, 2.2) - 0.5) < 0.01);
    assert(d.g < d.r && d.r == d.b);
    assert(dimmed(g, 1u).r >= kFloor);
}

static void testKelvin() {
    assert(neutral(fromKelvin(0u)) && neutral(fromKelvin(6940u)) && neutral(fromKelvin(9000u)));
    assert(same(fromKelvin(2610u), Gains{0x8000u, 0x5f5cu, 0x3333u}) && same(fromKelvin(1000u), fromKelvin(2610u)));   // stock table
    assert(same(fromKelvin(4290u), Gains{0x8000u, 0x73d7u, 0x5c29u}));
    Gains before = fromKelvin(2610u);
    for (uint32_t k = 2611u; k <= 7000u; ++k) {
        const Gains g = fromKelvin(k);
        assert(g.r == kOne && g.g >= before.g && g.b >= before.b && g.b <= g.g);
        assert(g.b - before.b < 200u);   // no visible step
        before = g;
    }
    assert(same(both(fromKelvin(3275u), fromKelvin(0u)), fromKelvin(3275u)));
}

int main() {
    testKelvin();
    testEncode();
    testMatrix();
    testPlausible();
    testDim();
    puts("colour_host_test: ok");
    return 0;
}

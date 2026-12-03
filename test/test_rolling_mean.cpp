#include "rolling_mean.h"
#include <math.h>
#include <stdio.h>

static int g_fail = 0;
static void check(bool ok, const char* what) {
    printf("%s %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) g_fail++;
}
static bool near(float a, float b) { return fabsf(a - b) < 1e-4f; }

int main() {
    RollingMean<3> m;
    check(near(m.value(), 0.0f), "empty mean is 0");
    check(near(m.add(20.0f), 20.0f), "first sample is the mean");
    check(near(m.add(21.0f), 20.5f), "partial window averages what it has");
    check(near(m.add(22.0f), 21.0f), "full window");
    check(near(m.add(26.0f), 23.0f), "oldest sample drops out");
    check(near(m.value(), 23.0f), "value() repeats the last mean");
    for (int i = 0; i < 100000; i++) m.add(i % 2 ? 19.9f : 20.1f);
    check(fabsf(m.value() - 20.0f) < 0.1f, "no drift after many samples");
    return g_fail ? 1 : 0;
}

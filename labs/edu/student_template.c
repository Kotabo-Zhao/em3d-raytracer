/* student_template.c — 学员插槽模板 (P7). 编译成动态库后交给评分器:
 *   cc -O2 -shared -fPIC labs/edu/student_template.c -o libstu.so
 *   ./build/em3d_cli edu grade --slot-lib ./libstu.so --answers answers.json --out grade.json
 * 导出名必须是 student_<slot> (见 em3d_cli edu slots); 没导出的插槽用参考实现评分。
 * 编译时加 -DEDU_BUG 会故意引入一个常见错误 (CRC 初值不为 0), 用来看评分器怎样报 "第一处不一致"。 */
#include <stdint.h>

/* TS 38.212 §5.1 CRC24A: g(D) = D^24 + D^23 + D^18 + D^17 + D^14 + D^11 + D^10 + D^7 + D^6 + D^5 + D^4 + D^3 + D + 1 */
uint32_t student_crc24a(const uint8_t *bits, int n) {
#ifdef EDU_BUG
    uint32_t r = 0xFFFFFFu;   /* 错误: 38.212 规定移位寄存器初值为 0 */
#else
    uint32_t r = 0;
#endif
    for (int i = 0; i < n; i++) {
        uint32_t fb = ((r >> 23) & 1u) ^ (bits[i] & 1u);
        r = (r << 1) & 0xFFFFFFu;
        if (fb) r ^= 0x864CFBu;
    }
    return r;
}

/* TS 38.211 §5.2.1: x1(n+31) = x1(n+3) ⊕ x1(n), x2(n+31) = x2(n+3) ⊕ x2(n+2) ⊕ x2(n+1) ⊕ x2(n), c(n) = x1(n+Nc) ⊕ x2(n+Nc) */
void student_gold(uint32_t c_init, int n, uint8_t *out) {
    uint32_t x1 = 1, x2 = c_init & 0x7FFFFFFFu;
    for (int i = 0; i < 1600 + n; i++) {
        if (i >= 1600) out[i - 1600] = (uint8_t)((x1 ^ x2) & 1u);
        uint32_t b1 = ((x1 >> 3) ^ x1) & 1u;
        uint32_t b2 = ((x2 >> 3) ^ (x2 >> 2) ^ (x2 >> 1) ^ x2) & 1u;
        x1 = (x1 >> 1) | (b1 << 30);
        x2 = (x2 >> 1) | (b2 << 30);
    }
}

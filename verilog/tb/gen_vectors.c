/* C 侧参考向量：用公开 API 的 fccf_send_cmd_data() 编码同一组请求，
 * 输出格式与 tb_fccf.v 的 sim/tx_vectors.log 完全一致（每行 `#n ` + 小写 hex）。
 * Makefile 的 cross 目标会 diff 这两个文件，确认 Verilog 编码器逐字节对齐 C。
 *
 * 编译：
 *   zig cc -std=c99 -I c/src -o verilog/sim/gen_vectors.exe \
 *      verilog/tb/gen_vectors.c c/src/fccf.c c/src/crc.c
 */
#include <stdio.h>
#include <string.h>

#include "fccf.h"

static uint8_t tx[65552], rx[128], out[65552];
static uint32_t out_len;

static void fake_write(void *ctx, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    memcpy(out + out_len, data, len);
    out_len += len;
}

static void emit(int n, uint32_t dst, uint32_t src, uint32_t cmd,
                 int echo, int crc, const uint8_t *data, uint32_t len)
{
    fccf node;
    fccf_config cfg = fccf_config_default();
    uint32_t i;

    cfg.crc = (crc != 0);
    cfg.echo = (echo != 0);
    cfg.addr = src;                 /* 源地址 = 本机地址 */
    cfg.dst = dst;
    cfg.tx_buf = tx;
    cfg.tx_cap = (uint32_t)sizeof(tx);
    cfg.rx_buf = rx;
    cfg.rx_cap = (uint32_t)sizeof(rx);
    cfg.dup_buf = NULL;
    cfg.dup_cap = 0;
    cfg.write = fake_write;

    if (fccf_init(&node, &cfg) != FCCF_OK) {
        fprintf(stderr, "init failed\n");
        return;
    }

    out_len = 0;
    if (fccf_send_cmd_data(&node, dst, cmd, data, len) != FCCF_OK) {
        fprintf(stderr, "send %d failed\n", n);
        return;
    }

    printf("#%d ", n);
    for (i = 0; i < out_len; i++)
        printf("%02x ", out[i]);
    printf("\n");
}

int main(void)
{
    static const uint8_t ok[1] = {0x00};
    static const uint8_t raw[4] = {0x01, 0x02, 0x03, 0x04};
    static const uint8_t quad[4] = {0xDE, 0xAD, 0xBE, 0xEF};
    static const uint8_t busy[1] = {0x03};
    static uint8_t big[65536];
    uint32_t i;

    for (i = 0; i < sizeof(big); i++)
        big[i] = 0x5A;

    emit(1, 0, 0, 5, 1, 0, NULL, 0);              /* AF 24 05                     */
    emit(2, 0, 0, 5, 1, 0, ok, 1);                /* AF 25 05 01 00              */
    emit(3, 0, 0, 5, 1, 1, ok, 1);                /* AF 65 05 01 00 FF 45        */
    emit(4, 0, 0, 0, 0, 0, raw, 4);               /* AF 01 04 01 02 03 04        */
    emit(5, 0xA5, 1, 5, 1, 0, NULL, 0);           /* AF B4 A5 00 01 00 05         */
    emit(6, 0, 0, 5, 1, 0, quad, 4);              /* AF 25 05 04 DE AD BE EF     */
    emit(7, 0, 0, 0x5245, 0, 0, busy, 1);         /* AF 09 45 52 01 03           */
    emit(8, 0, 0, 5, 0, 1, big, sizeof(big));     /* 4B 长度 + 4B CRC32           */
    return 0;
}

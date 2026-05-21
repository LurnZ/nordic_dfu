#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <cstring>
#include <thread>
#include <chrono>
#include "serialPort.h"

#define MTU_SIZE 131
#define MAX_ACTUAL_PAYLOAD (((MTU_SIZE - 1) / 2) - 1)
#define MAX_OBJECT_SIZE 4096

#define SLIP_BYTE_END  0300
#define SLIP_BYTE_ESC  0333
#define SLIP_BYTE_ESC_END 0334
#define SLIP_BYTE_ESC_ESC 0335

static SerialPort *mSerialPort = nullptr;
static uint8_t encoded_slip_packet[MTU_SIZE];
static uint8_t payload[MAX_ACTUAL_PAYLOAD];
static uint8_t initData[1024];
static uint32_t initDataLen = 0;
static uint8_t imageData[100 * 1024];
static uint32_t imageDataLen = 0;

/* ---- helpers ---- */

static void nrf_delay_ms(int ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

/* ---- CRC-32/ISO-HDLC (standard ZIP/Ethernet poly 0xEDB88320) ---- */
static uint32_t g_crc_state;   /* raw state (pre-final-XOR), reset to 0xFFFFFFFF per object */
static uint32_t g_obj_offset;  /* bytes written in current object, for offset verification */

static uint32_t crc32_update(uint32_t state, const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        state ^= data[i];
        for (int j = 0; j < 8; j++)
            state = (state >> 1) ^ (0xEDB88320u & -(state & 1u));
    }
    return state;
}

static int uart_tx(const uint8_t *data, uint32_t len)
{
    int ret = mSerialPort->write(data, len);
    if (ret != (int)len) {
        fprintf(stderr, "UART tx error: wrote %d of %u\n", ret, len);
        return -1;
    }
    return 0;
}

static void uart_tx_wait_done(void)
{
    nrf_delay_ms(20);
}

/* ---- SLIP encode ---- */

static int slip_encode(uint8_t *p_output, const uint8_t *p_input,
                       uint32_t input_length, uint32_t *p_output_length)
{
    if (!p_output || !p_input || !p_output_length)
        return -1;

    *p_output_length = 0;
    for (uint32_t i = 0; i < input_length; i++) {
        switch (p_input[i]) {
        case SLIP_BYTE_END:
            p_output[(*p_output_length)++] = SLIP_BYTE_ESC;
            p_output[(*p_output_length)++] = SLIP_BYTE_ESC_END;
            break;
        case SLIP_BYTE_ESC:
            p_output[(*p_output_length)++] = SLIP_BYTE_ESC;
            p_output[(*p_output_length)++] = SLIP_BYTE_ESC_ESC;
            break;
        default:
            p_output[(*p_output_length)++] = p_input[i];
        }
    }
    p_output[(*p_output_length)++] = SLIP_BYTE_END;
    return 0;
}

static void slip_send(const uint8_t *data, uint32_t len)
{
    uint32_t enc_len;
    slip_encode(encoded_slip_packet, data, len, &enc_len);
    uart_tx(encoded_slip_packet, enc_len);
    uart_tx_wait_done();
}

/* ---- SLIP decode (response) ---- */

static int slip_read_response(uint8_t *buf, uint32_t buf_size, int timeout_ms)
{
    uint32_t idx = 0;
    bool escaping = false;
    auto start = std::chrono::steady_clock::now();

    while (idx < buf_size) {
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start).count();
        if (elapsed > timeout_ms)
            return -1;

        uint8_t c;
        int n = mSerialPort->read(&c, 1);
        if (n <= 0) {
            nrf_delay_ms(5);
            continue;
        }

        if (c == SLIP_BYTE_END) {
            return (idx >= 2) ? (int)idx : 0;
        }
        if (c == SLIP_BYTE_ESC) {
            escaping = true;
            continue;
        }
        if (escaping) {
            buf[idx++] = (c == SLIP_BYTE_ESC_END) ? SLIP_BYTE_END : SLIP_BYTE_ESC;
            escaping = false;
        } else {
            buf[idx++] = c;
        }
    }
    return -1;
}

/** Read response and check: 0x60 <expected_opcode> <0x01=success> */
static bool check_ok(uint8_t expected_opcode)
{
    uint8_t resp[16];
    int len = slip_read_response(resp, sizeof(resp), 2000);
    if (len < 3) {
        fprintf(stderr, "DFU: no response for opcode 0x%02x (len=%d)\n", expected_opcode, len);
        return false;
    }
    if (resp[0] != 0x60) {
        fprintf(stderr, "DFU: bad response header 0x%02x for opcode 0x%02x\n",
                resp[0], expected_opcode);
        return false;
    }
    if (resp[1] != expected_opcode) {
        fprintf(stderr, "DFU: response opcode mismatch: expected 0x%02x, got 0x%02x\n",
                expected_opcode, resp[1]);
        return false;
    }
    uint8_t result = resp[2];
    if (result != 0x01) {
        fprintf(stderr, "DFU: opcode 0x%02x failed, result=0x%02x\n", expected_opcode, result);
        return false;
    }
    printf("DFU: opcode 0x%02x OK\n", expected_opcode);
    return true;
}

/* ---- DFU commands ---- */

static bool dfu_ping(void)
{
    uint8_t data[] = {0x09, 0x01};
    slip_send(data, sizeof(data));
    return check_ok(0x09);
}

static bool dfu_set_prn(uint16_t prn)
{
    uint8_t data[3] = {0x02, (uint8_t)prn, (uint8_t)(prn >> 8)};
    slip_send(data, sizeof(data));
    return check_ok(0x02);
}

static bool dfu_create_object(uint8_t type, uint32_t size)
{
    uint8_t data[6];
    data[0] = 0x01;
    data[1] = type;
    data[2] = (uint8_t)(size);
    data[3] = (uint8_t)(size >> 8);
    data[4] = (uint8_t)(size >> 16);
    data[5] = (uint8_t)(size >> 24);
    slip_send(data, sizeof(data));
    nrf_delay_ms(5);
    return check_ok(0x01);
}

static void dfu_write_object(const uint8_t *chunk, uint32_t chunk_len)
{
    /* opcode 0x08 + payload, SLIP-encoded as one packet, no per-write response (PRN=0) */
    uint8_t raw[1 + MAX_ACTUAL_PAYLOAD];
    raw[0] = 0x08;
    memcpy(raw + 1, chunk, chunk_len);
    slip_send(raw, 1 + chunk_len);
    g_crc_state   = crc32_update(g_crc_state, chunk, chunk_len);
    g_obj_offset += chunk_len;
}

static bool dfu_crc(void)
{
    uint8_t data[] = {0x03};
    slip_send(data, sizeof(data));
    nrf_delay_ms(5);

    uint8_t resp[16];
    int len = slip_read_response(resp, sizeof(resp), 2000);
    if (len < 11) {
        fprintf(stderr, "DFU: CRC response too short (len=%d)\n", len);
        return false;
    }
    if (resp[0] != 0x60 || resp[1] != 0x03 || resp[2] != 0x01) {
        fprintf(stderr, "DFU: CRC response error (result=0x%02x)\n", resp[2]);
        return false;
    }
    uint32_t reported_offset = (uint32_t)resp[3]        | ((uint32_t)resp[4]  << 8)
                             | ((uint32_t)resp[5] << 16) | ((uint32_t)resp[6] << 24);
    uint32_t reported_crc    = (uint32_t)resp[7]        | ((uint32_t)resp[8]  << 8)
                             | ((uint32_t)resp[9] << 16) | ((uint32_t)resp[10] << 24);
    uint32_t computed_crc = g_crc_state ^ 0xFFFFFFFFu;

    if (reported_offset != g_obj_offset) {
        fprintf(stderr, "DFU: offset mismatch: expected %u, got %u\n", g_obj_offset, reported_offset);
        return false;
    }
    if (reported_crc != computed_crc) {
        fprintf(stderr, "DFU: CRC mismatch: expected 0x%08X, got 0x%08X\n", computed_crc, reported_crc);
        return false;
    }
    printf("DFU: CRC OK (offset=%u crc=0x%08X)\n", reported_offset, reported_crc);
    return true;
}

static bool dfu_execute(void)
{
    uint8_t data[] = {0x04};
    slip_send(data, sizeof(data));
    nrf_delay_ms(5);
    return check_ok(0x04);
}

/* ---- High-level transfers ---- */

static bool dfu_send_init_packet(void)
{
    printf("DFU: sending init packet (%u bytes)\n", initDataLen);

    g_crc_state  = 0xFFFFFFFFu;
    g_obj_offset = 0;

    if (!dfu_create_object(0x01, initDataLen))
        return false;

    const uint8_t *p = initData;
    uint32_t remaining = initDataLen;
    while (remaining > 0) {
        uint32_t n = (remaining >= MAX_ACTUAL_PAYLOAD) ? MAX_ACTUAL_PAYLOAD : remaining;
        dfu_write_object(p, n);
        p += n;
        remaining -= n;
    }

    if (!dfu_crc())
        return false;
    if (!dfu_execute())
        return false;

    printf("DFU: init packet done\n");
    return true;
}

static bool dfu_send_image(void)
{
    printf("DFU: sending image (%u bytes)\n", imageDataLen);

    const uint8_t *p = imageData;
    uint32_t remaining = imageDataLen;
    g_obj_offset = 0;
    g_crc_state  = 0xFFFFFFFFu;
    while (remaining > 0) {
        uint32_t obj_size = (remaining >= MAX_OBJECT_SIZE) ? MAX_OBJECT_SIZE : remaining;

        if (!dfu_create_object(0x02, obj_size))
            return false;

        uint32_t obj_remaining = obj_size;
        while (obj_remaining > 0) {
            uint32_t chunk = (obj_remaining >= MAX_ACTUAL_PAYLOAD) ? MAX_ACTUAL_PAYLOAD : obj_remaining;
            dfu_write_object(p, chunk);
            p += chunk;
            obj_remaining -= chunk;
        }
        remaining -= obj_size;

        if (!dfu_crc())
            return false;
        if (!dfu_execute())
            return false;
    }

    printf("DFU: image done\n");
    return true;
}

/* ---- Entry point ---- */

bool serial_dfu_transport_init(SerialPort *serialPort, char *dir)
{
    mSerialPort = serialPort;
    if (!mSerialPort) {
        fprintf(stderr, "serial port is null\n");
        return false;
    }

    const char *INIT_FILE = "app_new.dat";
    const char *IMAGE_FILE = "app_new.bin";

    char path[256];

    snprintf(path, sizeof(path), "%s/%s",
             (dir && dir[0]) ? dir : ".", INIT_FILE);
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        fprintf(stderr, "cannot open %s\n", path);
        return false;
    }
    initDataLen = fread(initData, 1, sizeof(initData), fp);
    fclose(fp);
    printf("init: %s (%u bytes)\n", path, initDataLen);

    snprintf(path, sizeof(path), "%s/%s",
             (dir && dir[0]) ? dir : ".", IMAGE_FILE);
    fp = fopen(path, "rb");
    if (!fp) {
        fprintf(stderr, "cannot open %s\n", path);
        return false;
    }
    imageDataLen = fread(imageData, 1, sizeof(imageData), fp);
    fclose(fp);
    printf("image: %s (%u bytes)\n", path, imageDataLen);

    nrf_delay_ms(500);

    if (!dfu_ping()) {
        fprintf(stderr, "DFU FAILED at ping\n");
        return false;
    }
    nrf_delay_ms(200);

    if (!dfu_set_prn(0)) {
        fprintf(stderr, "DFU FAILED at set_prn\n");
        return false;
    }
    nrf_delay_ms(200);

    if (!dfu_send_init_packet()) {
        fprintf(stderr, "DFU FAILED at init packet\n");
        return false;
    }
    nrf_delay_ms(500);

    if (!dfu_send_image()) {
        fprintf(stderr, "DFU FAILED at image\n");
        return false;
    }

    printf("DFU SUCCESS\n");
    return true;
}

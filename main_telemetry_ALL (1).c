/* ===== main_telemetry — НЭГ ФАЙЛТ ХУВИЛБАР (protocol.h + protocol.c + hw.h + hw.c + main_telemetry.c) =====
 * mikroC: энэ файлын бүх агуулгыг project-ийн үндсэн .c файлд хуулж тавина. Өөр файл нэмэх шаардлагагүй. */

/* ---------------- protocol.h ---------------- */
/*
 * protocol.h  —  B5 "Хэмжилтийн телеметрийн холбоос" binary packet protocol
 *
 * Энэ файл ямар ч хардвераас хамааралгүй (portable C).
 * mikroC PRO for ARM дээр ч, PC дээр gcc-ээр ч адилхан хөрвүүлэгдэнэ
 * -> CRC, parser-ийг PC дээр тестлэх боломжтой.
 *
 * ФРЕЙМИЙН БҮТЭЦ (бүх олон байтат тоо little-endian):
 *
 *  offset: 0     1     2     3     4..5   6..9        10 .. 10+N-1   last 2
 *        +-----+-----+-----+------+------+-----------+--------------+---------+
 *        | AA  | 55  | LEN | TYPE | SEQ  | TIMESTAMP | PAYLOAD (N)  | CRC16   |
 *        +-----+-----+-----+------+------+-----------+--------------+---------+
 *         header(2)    1     1      2       4 (ms)        N             2
 *
 *  LEN   = TYPE..PAYLOAD-ийн байтын тоо = 1 + 2 + 4 + N   (7..PROTO_MAX_LEN)
 *  CRC16 = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), LEN байтаас
 *          PAYLOAD-ийн сүүлийн байт хүртэл тооцно (header ороогүй).
 *          -> LEN эвдэрвэл ч CRC алдаа гарна.
 *  Нийт фреймийн урт = 2 + 1 + LEN + 2 = LEN + 5
 */
#ifndef B5_PROTOCOL_H
#define B5_PROTOCOL_H

/* ---- төрлүүд: mikroC-д <stdint.h> байхгүй тул өөрсдөө тодорхойлно.
 *      Бүх тооцоонд & 0xFF / & 0xFFFF mask хэрэглэдэг тул int-ийн
 *      жинхэнэ өргөнөөс үр дүн хамаарахгүй. ---- */
#if defined(__GNUC__)
  #include <stdint.h>
  typedef uint8_t  u8;
  typedef uint16_t u16;
  typedef uint32_t u32;
  typedef int32_t  s32;
#else
  typedef unsigned char  u8;
  typedef unsigned int   u16;
  typedef unsigned long  u32;
  typedef signed long    s32;
#endif

#define PROTO_SOF1          0xAA
#define PROTO_SOF2          0x55
#define PROTO_HDR_FIELDS    7      /* TYPE(1)+SEQ(2)+TS(4) */
#define PROTO_MAX_PAYLOAD   32
#define PROTO_MAX_LEN       (PROTO_HDR_FIELDS + PROTO_MAX_PAYLOAD)
#define PROTO_MAX_FRAME     (PROTO_MAX_LEN + 5)

/* ---- MCU -> PC ---- */
#define T_TELEMETRY   0x01  /* adc_raw u16, temp_c100 s16, flags u8          (5)  */
#define T_STATUS      0x02  /* tx_cnt u32, rx_ok u16, rx_crc u16, rx_len u16,
                               rx_tmo u16, rx_ovr u16                          (14) */
#define T_PONG        0x03  /* token u32 (PING-ээс хуулна)                      (4)  */
#define T_BOOT        0x04  /* hclk_khz u32, pclk1_khz u32, pclk2_khz u32,
                               baud u32, ds_family u8                         (17) */
#define T_NACK        0x05  /* reason u8, info u8                              (2)  */
#define T_ACK         0x06  /* cmd_type u8                                     (1)  */
/* ---- PC -> MCU ---- */
#define T_PING        0x81  /* token u32                                       (4)  */
#define T_SET_PERIOD  0x82  /* period_ms u16 (0 = аль болох хурдан)             (2)  */
#define T_RESET_CNT   0x83  /* (0)                                                  */

/* NACK reason */
#define NACK_UNKNOWN_TYPE  1
#define NACK_BAD_PAYLOAD   2

/* TELEMETRY flags */
#define TF_TEMP_VALID   0x01
#define TF_DS_CRC_ERR   0x02
#define TF_DS_ABSENT    0x04

/* parser-ийн үр дүн (байт бүрт буцаана) */
#define PR_NONE      0   /* фрейм дуусаагүй */
#define PR_OK        1   /* бүтэн, CRC зөв фрейм бэлэн */
#define PR_CRC_ERR   2   /* CRC таарсангүй -> resync */
#define PR_LEN_ERR   3   /* LEN хүрээнээс гарсан -> resync */

typedef struct {
    u8  buf[PROTO_MAX_FRAME];  /* хүлээн авч буй фрейм */
    u8  idx;                   /* buf-д хэдэн байт байгаа */
    u8  need;                  /* бүтэн фреймд хэдэн байт хэрэгтэй (0 = мэдэхгүй) */
    /* амжилттай фреймийн талбарууд */
    u8  type;
    u16 seq;
    u32 ts;
    u8  plen;
    u8  payload[PROTO_MAX_PAYLOAD];
    /* оролтын дараалал: шинэ байт + resync үед буцааж оруулсан байтууд */
    u8  q[PROTO_MAX_FRAME + 2];
    u8  q_n;                   /* q-д байгаа байтын тоо */
    u8  q_pos;                 /* дараагийн боловсруулах байт */
    u16 garbage;               /* фреймд хамааралгүй хаягдсан байт (статистик) */
} proto_parser_t;

/* CRC */
u16  crc16_ccitt(u8 *buf, u16 len);
u16  crc16_update(u16 crc, u8 b);
u8   crc8_dallas(u8 *buf, u8 len);   /* DS1820 scratchpad CRC */

/* little-endian туслахууд */
void put_u16(u8 *p, u16 v);
void put_u32(u8 *p, u32 v);
u16  get_u16(u8 *p);
u32  get_u32(u8 *p);

/* фрейм угсрах: out-д бичээд нийт уртыг буцаана */
u8   proto_build(u8 *out, u8 type, u16 seq, u32 ts, u8 *payload, u8 plen);

/* parser — хэрэглэх арга:
 *     proto_parser_feed(&P, byte);
 *     while ((r = proto_parser_poll(&P)) != PR_NONE) { ...r-г боловсруулна... }
 *   Нэг байт нэмэхэд хэд хэдэн үр дүн гарч болно (жишээ нь: CRC алдаа,
 *   дараа нь resync хийгээд дотор нь нуугдсан зөв фрейм) тул while хэрэгтэй.
 *   feed()-ийг дахин дуудахаас өмнө poll()-ийг PR_NONE хүртэл заавал дууд. */
void proto_parser_reset(proto_parser_t *p);
void proto_parser_feed(proto_parser_t *p, u8 b);
u8   proto_parser_poll(proto_parser_t *p);         /* PR_xxx */
u8   proto_parser_busy(proto_parser_t *p);         /* хагас фрейм байгаа эсэх */
/* Тасарсан пакет: удаан хугацаанд байт ирээгүй үед дууд.
 * Хагас фрейм байвал эхний байтыг хаяж resync хийнэ, 1 буцаана. */
u8   proto_parser_timeout(proto_parser_t *p);

#endif

/* ---------------- protocol.c ---------------- */
/*
 * protocol.c  —  CRC + фрейм угсралт + resync хийдэг parser (portable C)
 * Тайлбар, фреймийн зураг protocol.h-д бий.
 */

/* ===================== CRC-16/CCITT-FALSE =====================
 * poly x^16 + x^12 + x^5 + 1 = 0x1021, init 0xFFFF, reflect үгүй, xorout 0.
 * Шалгах утга: "123456789" -> 0x29B1                                  */
u16 crc16_update(u16 crc, u8 b)
{
    u8 i;
    crc = (crc ^ ((u16)b << 8)) & 0xFFFF;
    for (i = 0; i < 8; i++) {
        if (crc & 0x8000) crc = ((crc << 1) ^ 0x1021) & 0xFFFF;
        else              crc = (crc << 1) & 0xFFFF;
    }
    return crc;
}

u16 crc16_ccitt(u8 *buf, u16 len)
{
    u16 crc = 0xFFFF;
    u16 i;
    for (i = 0; i < len; i++) crc = crc16_update(crc, buf[i]);
    return crc;
}

/* ===================== Dallas/Maxim CRC-8 =====================
 * poly x^8 + x^5 + x^4 + 1 (reflected 0x8C), init 0.
 * DS1820 scratchpad-ийн 9 байтыг бүгдийг нь оруулахад 0 гарвал зөв. */
u8 crc8_dallas(u8 *buf, u8 len)
{
    u8 crc = 0, i, j, b;
    for (i = 0; i < len; i++) {
        b = buf[i];
        for (j = 0; j < 8; j++) {
            u8 mix = (crc ^ b) & 0x01;
            crc >>= 1;
            if (mix) crc ^= 0x8C;
            b >>= 1;
        }
    }
    return crc;
}

/* ===================== little-endian ===================== */
void put_u16(u8 *p, u16 v) { p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; }
void put_u32(u8 *p, u32 v)
{
    p[0] = v & 0xFF;         p[1] = (v >> 8) & 0xFF;
    p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
}
u16 get_u16(u8 *p) { return (u16)(p[0] | ((u16)p[1] << 8)); }
u32 get_u32(u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

/* ===================== фрейм угсрах ===================== */
u8 proto_build(u8 *out, u8 type, u16 seq, u32 ts, u8 *payload, u8 plen)
{
    u8  len, i;
    u16 crc;
    if (plen > PROTO_MAX_PAYLOAD) plen = PROTO_MAX_PAYLOAD;
    len = PROTO_HDR_FIELDS + plen;

    out[0] = PROTO_SOF1;
    out[1] = PROTO_SOF2;
    out[2] = len;
    out[3] = type;
    put_u16(&out[4], seq);
    put_u32(&out[6], ts);
    for (i = 0; i < plen; i++) out[10 + i] = payload[i];

    crc = crc16_ccitt(&out[2], (u16)len + 1);      /* LEN .. payload */
    put_u16(&out[3 + len], crc);
    return len + 5;
}

/* ===================== parser ===================== */
void proto_parser_reset(proto_parser_t *p)
{
    p->idx = 0; p->need = 0;
    p->q_n = 0; p->q_pos = 0;
    p->garbage = 0;
}

void proto_parser_feed(proto_parser_t *p, u8 b)
{
    /* q-ийн боловсруулсан хэсгийг шахна */
    if (p->q_pos > 0) {
        u8 i, n = p->q_n - p->q_pos;
        for (i = 0; i < n; i++) p->q[i] = p->q[p->q_pos + i];
        p->q_n = n; p->q_pos = 0;
    }
    if (p->q_n < sizeof(p->q)) p->q[p->q_n++] = b;
}

/* RESYNC: buf[0]-ийг (буруу 0xAA) хаяад, buf[1..idx)-ийг дарааллын
 * эхэнд буцааж оруулна. Ингэснээр алдаатай фреймийн дотор нуугдсан
 * дараагийн 0xAA 0x55-аас дахин эхэлж чадна. */
static void resync(proto_parser_t *p)
{
    u8 tmp[PROTO_MAX_FRAME + 2];
    u8 n = 0, i;
    for (i = 1; i < p->idx; i++)        tmp[n++] = p->buf[i];
    for (i = p->q_pos; i < p->q_n; i++) if (n < sizeof(tmp)) tmp[n++] = p->q[i];
    for (i = 0; i < n; i++) p->q[i] = tmp[i];
    p->q_n = n; p->q_pos = 0;
    p->idx = 0; p->need = 0;
}

u8 proto_parser_busy(proto_parser_t *p) { return p->idx > 0; }

u8 proto_parser_timeout(proto_parser_t *p)
{
    if (p->idx == 0) return 0;
    resync(p);
    return 1;
}

u8 proto_parser_poll(proto_parser_t *p)
{
    while (p->q_pos < p->q_n) {
        u8 b = p->q[p->q_pos++];

        if (p->idx == 0) {                         /* SOF1 хайж байна */
            if (b == PROTO_SOF1) p->buf[p->idx++] = b;
            else p->garbage++;
            continue;
        }
        if (p->idx == 1) {                         /* SOF2 */
            if (b == PROTO_SOF2) { p->buf[p->idx++] = b; continue; }
            p->garbage++;                          /* AA дараа 55 биш */
            p->idx = 0;
            p->q_pos--;                            /* энэ байт өөрөө AA байж болно */
            continue;
        }
        p->buf[p->idx++] = b;
        if (p->idx == 3) {                         /* LEN шалгах */
            if (b < PROTO_HDR_FIELDS || b > PROTO_MAX_LEN) {
                resync(p);
                return PR_LEN_ERR;
            }
            p->need = b + 5;
            continue;
        }
        if (p->need && p->idx >= p->need) {        /* бүтэн фрейм */
            u8  len = p->buf[2];
            u16 crc_rx = get_u16(&p->buf[3 + len]);
            u16 crc_ca = crc16_ccitt(&p->buf[2], (u16)len + 1);
            u8  i;
            if (crc_rx != crc_ca) {
                resync(p);
                return PR_CRC_ERR;
            }
            p->type = p->buf[3];
            p->seq  = get_u16(&p->buf[4]);
            p->ts   = get_u32(&p->buf[6]);
            p->plen = len - PROTO_HDR_FIELDS;
            for (i = 0; i < p->plen; i++) p->payload[i] = p->buf[10 + i];
            p->idx = 0; p->need = 0;
            return PR_OK;
        }
    }
    return PR_NONE;
}

/* ---------------- hw.h ---------------- */
/*
 * hw.h  —  EasyMx PRO v7 for STM32 (STM32F107VCT6) хардварын давхарга
 *          Бүгд REGISTER түвшинд бичигдсэн (mikroC-ийн UART/ADC/OneWire
 *          library ашиглаагүй). Регистрийн бит бүрийг RM0008-ийн бүлэгтэй
 *          холбож тайлбарласан.
 *
 *  ┌──────────────────────────── PIN MAPPING ─────────────────────────────┐
 *  │ Функц            │ MCU pin │ Периферал      │ Самбар дээрх тохиргоо   │
 *  ├──────────────────┼─────────┼────────────────┼─────────────────────────┤
 *  │ USB-UART A  TX   │ PA9     │ USART1_TX      │ SW12.1 = ON             │
 *  │ USB-UART A  RX   │ PA10    │ USART1_RX      │ SW12.2 = ON             │
 *  │ (эсвэл B)   TX   │ PD5     │ USART2_TX remap│ SW12.3 = ON             │
 *  │ (эсвэл B)   RX   │ PD6     │ USART2_RX remap│ SW12.4 = ON             │
 *  │ DS1820 DQ        │ PA3     │ GPIO open-drain│ SW14.6 = ON             │
 *  │ Потенциометр P1  │ PA4     │ ADC1_IN4       │ J8 -> PA4               │
 *  │ µs таймер        │  —      │ TIM2 (1 MHz)   │                         │
 *  │ ms тик           │  —      │ TIM3 (1 kHz IRQ)                         │
 *  └──────────────────┴─────────┴────────────────┴─────────────────────────┘
 *   SW14.7 (LM35->PC0) = OFF байлгана. Кварц X1 = 25 MHz (8 биш!).
 */
#ifndef B5_HW_H
#define B5_HW_H


/* ====== ТОХИРГОО: эндээс сонгоно ====== */
#define UART_SEL      1        /* 1 = USB-UART A (USART1, PA9/PA10)
                                  2 = USB-UART B (USART2 remap, PD5/PD6) */
#define OW_PIN_PB10   0        /* 0 = PA3 (SW14.6, mikroE жишээгээр батлагдсан), 1 = PB10 (SW14.5) */
#define ADC_CHANNEL   4        /* PA4 = ADC12_IN4 (J8-ийг PA4 дээр тавина) */

/* тооцоолсон clock-ууд (kHz) — hw_clock_info() бөглөнө */
extern u32 g_hclk_khz, g_pclk1_khz, g_pclk2_khz, g_tim_apb1_khz;
extern u32 g_baud;

/* UART алдааны тоолуур (ISR дотор нэмэгдэнэ) */
extern volatile u16 g_uart_ovr;   /* overrun: байт уншиж амжаагүй */
extern volatile u16 g_uart_fe;    /* framing error: ихэнхдээ baud таарахгүй! */

void hw_clock_info(void);

/* ---- UART ---- */
void uart_setup(u32 baud);
void uart_putc(u8 c);
void uart_send_buf(u8 *d, u8 n);
void uart_puts(char *s);
void uart_put_dec(s32 v);
void uart_put_hex8(u8 v);
void uart_put_fixed2(s32 v100);   /* 2534 -> "25.34" */
u16  uart_available(void);
u8   uart_getc(void);

/* ---- цаг ---- */
void tick_init(void);             /* TIM2 = 1 MHz free-run, TIM3 = 1 kHz IRQ */
u32  millis(void);
void udelay(u16 us);
void delay_ms_hw(u32 ms);

/* ---- ADC ---- */
void adc_setup(void);
u16  adc_sample(void);
u16  adc_sample_avg(u8 n);

/* ---- 1-Wire / DS1820 ---- */
u8   onewire_reset(void);              /* 1 = presence pulse ирсэн (мэдрэгч байна) */
void onewire_write(u8 b);
u8   onewire_read(void);
u8   ds_init(void);               /* family code буцаана (0x10 = DS1820), 0 = байхгүй */
u8   ds_start_conversion(void);   /* 1 = OK */
u8   ds_read_temp(s32 *t100);     /* TF_xxx flags буцаана, *t100 = °C * 100 */
extern u8 g_ds_family;
extern u8 g_ds_scratch[9];        /* debug-д зориулж сүүлийн scratchpad */

#endif

/* ---------------- hw.c ---------------- */
/*
 * hw.c  —  STM32F107VCT6 register түвшний драйверууд (mikroC PRO for ARM)
 *
 * Лавлах: RM0008 Reference Manual (cd00171190)
 *   §8   RCC  (clock, enable бит)        §9  GPIO/AFIO (CRL/CRH, MAPR)
 *   §11  ADC                              §15 General-purpose timers (TIM2..5)
 *   §27  USART
 */

u32 g_hclk_khz, g_pclk1_khz, g_pclk2_khz, g_tim_apb1_khz;
u32 g_baud;
volatile u16 g_uart_ovr = 0;
volatile u16 g_uart_fe  = 0;
u8 g_ds_family = 0;
u8 g_ds_scratch[9];

/* =====================================================================
 *  CLOCK  —  яагаад чухал вэ?
 *  USART-ийн BRR = f_PCLK / baud. Хэрэв код "8 MHz" гэж бодоод BRR
 *  тооцоолсон боловч mikroC-ийн Edit Project scheme нь 25 MHz кварц +
 *  PLL-ээр жишээ нь 72 MHz болгосон бол baud 9 дахин зөрнө -> echo
 *  хогтой (garbled) буцна. Тиймээс бодит утгыг RCC_CFGR-аас уншина.
 * ===================================================================== */
static u32 apb_div(u32 ppre)          /* RM0008 §8.3.2 PPRE1/PPRE2 */
{
    if ((ppre & 4) == 0) return 1;    /* 0xx: хуваахгүй */
    return 2UL << (ppre & 3);         /* 100:/2 101:/4 110:/8 111:/16 */
}

void hw_clock_info(void)
{
    u32 cfgr = RCC_CFGR;
    u32 d1, d2;
    g_hclk_khz  = Get_Fosc_kHz();                 /* mikroC project-ийн core clock */
    d1 = apb_div((cfgr >> 8)  & 7);               /* PPRE1 = bits 10:8  (APB1) */
    d2 = apb_div((cfgr >> 11) & 7);               /* PPRE2 = bits 13:11 (APB2) */
    g_pclk1_khz = g_hclk_khz / d1;
    g_pclk2_khz = g_hclk_khz / d2;
    /* RM0008 §8.2: APB prescaler != 1 бол таймерын clock = 2 x PCLK */
    g_tim_apb1_khz = (d1 == 1) ? g_pclk1_khz : g_pclk1_khz * 2;
}

/* =====================================================================
 *  UART  (USART1 PA9/PA10  эсвэл  USART2-remap PD5/PD6)
 * ===================================================================== */
#if UART_SEL == 1
  #define U_SR   USART1_SR
  #define U_DR   USART1_DR
  #define U_BRR  USART1_BRR
  #define U_CR1  USART1_CR1
  #define U_IVT  IVT_INT_USART1
#else
  #define U_SR   USART2_SR
  #define U_DR   USART2_DR
  #define U_BRR  USART2_BRR
  #define U_CR1  USART2_CR1
  #define U_IVT  IVT_INT_USART2
#endif

/* USART_SR бит (RM0008 §27.6.1) */
#define SR_FE    (1UL << 1)
#define SR_NE    (1UL << 2)
#define SR_ORE   (1UL << 3)
#define SR_RXNE  (1UL << 5)
#define SR_TC    (1UL << 6)
#define SR_TXE   (1UL << 7)

/* RX ring buffer — ISR бичнэ, main уншина */
#define RX_SIZE 256
static volatile u8  rx_buf[RX_SIZE];
static volatile u16 rx_head = 0, rx_tail = 0;

void uart_setup(u32 baud)
{
    u32 pclk_khz;
    g_baud = baud;

#if UART_SEL == 1
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 14); /* AFIOEN, IOPAEN, USART1EN */
    /* PA9  = TX: MODE=11 (50MHz output), CNF=10 (AF push-pull)  -> 0xB
       PA10 = RX: MODE=00 (input),        CNF=10 (pull-up/down)  -> 0x8, ODR=1 -> pull-up */
    GPIOA_CRH = (GPIOA_CRH & ~(0xFFUL << 4)) | (0xBUL << 4) | (0x8UL << 8);
    GPIOA_BSRR = (1UL << 10);
    pclk_khz = g_pclk2_khz;                    /* USART1 нь APB2 дээр */
#else
    RCC_APB2ENR |= (1UL << 0) | (1UL << 5);    /* AFIOEN, IOPDEN */
    RCC_APB1ENR |= (1UL << 17);                /* USART2EN */
    AFIO_MAPR   |= (1UL << 3);                 /* USART2_REMAP=1 -> TX=PD5, RX=PD6 (§9.3.8) */
    /* PD5 = bits 23:20, PD6 = bits 27:24 (CRL) */
    GPIOD_CRL = (GPIOD_CRL & ~(0xFFUL << 20)) | (0xBUL << 20) | (0x8UL << 24);
    GPIOD_BSRR = (1UL << 6);
    pclk_khz = g_pclk1_khz;                    /* USART2 нь APB1 дээр */
#endif

    U_CR1 = 0;                                  /* UE=0 үед тохируулна */
    /* BRR = f_PCLK / baud (дугуйлсан). 16x oversampling-д mantissa/fraction
       хоёр нь яг энэ тоонд аль хэдийн багтсан байдаг (§27.3.4). */
    U_BRR = (pclk_khz * 1000UL + baud / 2) / baud;
    /* UE(13) TE(3) RE(2) RXNEIE(5); 8 бит, parity үгүй, 1 stop = 8N1 */
    U_CR1 = (1UL << 13) | (1UL << 3) | (1UL << 2) | (1UL << 5);

    rx_head = rx_tail = 0;
    NVIC_IntEnable(U_IVT);
    EnableInterrupts();
}

#if UART_SEL == 1
void UART_RX_ISR() iv IVT_INT_USART1 ics ICS_AUTO
#else
void UART_RX_ISR() iv IVT_INT_USART2 ics ICS_AUTO
#endif
{
    u32 sr = U_SR;                       /* SR -> DR дарааллаар уншвал ORE/FE цэвэрлэгдэнэ */
    u8  d;
    if (sr & (SR_RXNE | SR_ORE)) {
        d = U_DR & 0xFF;
        if (sr & SR_ORE) g_uart_ovr++;
        if (sr & SR_FE)  g_uart_fe++;
        if (((rx_head + 1) & (RX_SIZE - 1)) != rx_tail) {
            rx_buf[rx_head] = d;
            rx_head = (rx_head + 1) & (RX_SIZE - 1);
        } else {
            g_uart_ovr++;                /* software buffer дүүрсэн */
        }
    }
}

u16 uart_available(void) { return (rx_head - rx_tail) & (RX_SIZE - 1); }

u8 uart_getc(void)
{
    u8 d;
    while (rx_head == rx_tail) ;
    d = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) & (RX_SIZE - 1);
    return d;
}

void uart_putc(u8 c)
{
    while ((U_SR & SR_TXE) == 0) ;       /* TDR хоосон болтол хүлээнэ */
    U_DR = c;
}

void uart_send_buf(u8 *d, u8 n)
{
    u8 i;
    for (i = 0; i < n; i++) uart_putc(d[i]);
}

void uart_puts(char *s)
{
    while (*s) uart_putc(*s++);
}

void uart_put_dec(s32 v)
{
    char t[12];
    u8 n = 0;
    u32 u;
    if (v < 0) { uart_putc('-'); u = (u32)(-v); } else u = (u32)v;
    do { t[n++] = '0' + (u % 10); u /= 10; } while (u);
    while (n) uart_putc(t[--n]);
}

void uart_put_hex8(u8 v)
{
    u8 hi = (v >> 4) & 0xF, lo = v & 0xF;
    uart_putc(hi < 10 ? '0' + hi : 'A' + hi - 10);
    uart_putc(lo < 10 ? '0' + lo : 'A' + lo - 10);
}

void uart_put_fixed2(s32 v100)
{
    u32 a;
    if (v100 < 0) { uart_putc('-'); a = (u32)(-v100); } else a = (u32)v100;
    uart_put_dec((s32)(a / 100));
    uart_putc('.');
    uart_putc('0' + (a / 10) % 10);
    uart_putc('0' + a % 10);
}

/* =====================================================================
 *  ЦАГ:  TIM2 = 1 MHz free-running (µs delay, 1-Wire)
 *        TIM3 = 1 kHz update interrupt (millis, timestamp)
 * ===================================================================== */
static volatile u32 ms_ticks = 0;

void tick_init(void)
{
    u32 psc = g_tim_apb1_khz / 1000UL - 1;      /* timer clock -> 1 MHz */

    RCC_APB1ENR |= (1UL << 0) | (1UL << 1);     /* TIM2EN, TIM3EN */

    TIM2_CR1 = 0;
    TIM2_PSC = psc;
    TIM2_ARR = 0xFFFF;
    TIM2_EGR = 1;                               /* UG: PSC-г шууд ачаална */
    TIM2_CR1 = 1;                               /* CEN */

    TIM3_CR1 = 0;
    TIM3_PSC = psc;                             /* 1 MHz */
    TIM3_ARR = 999;                             /* 1000 тик = 1 ms */
    TIM3_EGR = 1;
    TIM3_SR  = 0;                               /* UG-ийн UIF-г цэвэрлэнэ */
    TIM3_DIER = 1;                              /* UIE */
    NVIC_IntEnable(IVT_INT_TIM3);
    TIM3_CR1 = 1;
    EnableInterrupts();
}

void TIM3_ISR() iv IVT_INT_TIM3 ics ICS_AUTO
{
    TIM3_SR = 0;                                /* UIF цэвэрлэх (rc_w0) */
    ms_ticks++;
}

u32 millis(void) { return ms_ticks; }

void udelay(u16 us)
{
    u32 start = TIM2_CNT;
    while (((TIM2_CNT - start) & 0xFFFF) < us) ;
}

void delay_ms_hw(u32 ms)
{
    u32 t0 = millis();
    while ((millis() - t0) < ms) ;
}

/* =====================================================================
 *  ADC1 — потенциометр P1 (J8 -> PA4 = ADC12_IN4)
 * ===================================================================== */
#define CR2_ADON    (1UL << 0)
#define CR2_CAL     (1UL << 2)
#define CR2_RSTCAL  (1UL << 3)
#define CR2_EXTTRIG (1UL << 20)
#define CR2_SWSTART (1UL << 22)
#define SR_EOC      (1UL << 1)

void adc_setup(void)
{
    u32 pre;
    RCC_APB2ENR |= (1UL << 2) | (1UL << 4) | (1UL << 9);   /* IOPA, IOPC, ADC1EN */

    /* Аналог оролт: CNF=00 MODE=00 (§9.2) */
#if ADC_CHANNEL < 8
    GPIOA_CRL &= ~(0xFUL << (4 * ADC_CHANNEL));             /* PA0..PA7 = IN0..IN7 */
#elif ADC_CHANNEL >= 10
    GPIOC_CRL &= ~(0xFUL << (4 * (ADC_CHANNEL - 10)));      /* PC0..PC5 = IN10..IN15 */
#endif

    /* ADCCLK ≤ 14 MHz байх ёстой (§11.1). ADCPRE = RCC_CFGR bits 15:14 */
    if      (g_pclk2_khz / 2 <= 14000) pre = 0;   /* /2 */
    else if (g_pclk2_khz / 4 <= 14000) pre = 1;   /* /4 */
    else if (g_pclk2_khz / 6 <= 14000) pre = 2;   /* /6 */
    else                               pre = 3;   /* /8 */
    RCC_CFGR = (RCC_CFGR & ~(3UL << 14)) | (pre << 14);

    ADC1_CR1 = 0;                                  /* scan үгүй, 12 бит */
    /* EXTSEL=111 (SWSTART), EXTTRIG=1, ADON=1 -> асаана */
    ADC1_CR2 = CR2_ADON | CR2_EXTTRIG | (7UL << 17);
    udelay(10);                                  /* t_STAB */

    ADC1_CR2 |= CR2_RSTCAL;  while (ADC1_CR2 & CR2_RSTCAL) ;   /* §11.4 calibration */
    ADC1_CR2 |= CR2_CAL;     while (ADC1_CR2 & CR2_CAL) ;

    /* Sampling time = 239.5 цикл (хамгийн урт -> потенциометрийн өндөр эсэргүүцэлд тохиромжтой) */
#if ADC_CHANNEL < 10
    ADC1_SMPR2 |= (7UL << (3 * ADC_CHANNEL));
#else
    ADC1_SMPR1 |= (7UL << (3 * (ADC_CHANNEL - 10)));
#endif
    ADC1_SQR1 = 0;                                 /* L = 0 -> 1 хөрвүүлэлт */
    ADC1_SQR3 = ADC_CHANNEL;                       /* 1-р хөрвүүлэлт = энэ суваг */
}

u16 adc_sample(void)
{
    ADC1_CR2 |= CR2_SWSTART;
    while ((ADC1_SR & SR_EOC) == 0) ;
    return ADC1_DR & 0x0FFF;                       /* DR уншихад EOC цэвэрлэгдэнэ */
}

u16 adc_sample_avg(u8 n)
{
    u32 s = 0;
    u8 i;
    if (n == 0) n = 1;
    for (i = 0; i < n; i++) s += adc_sample();
    return (u16)(s / n);
}

/* =====================================================================
 *  1-WIRE (bit-bang, open-drain)   —   DS1820 DQ
 *  Самбар дээр DQ-д гадаад pull-up резистор (≈2.2–4.7k -> 3.3V) бий.
 *  MCU зөвхөн "0 руу татах" эсвэл "суллах" хоёр л үйлдэл хийнэ.
 *  Open-drain output горимд ч IDR-ээр шугамын бодит түвшинг уншиж болно.
 * ===================================================================== */
#if OW_PIN_PB10
  #define OW_LOW()      (GPIOB_BRR  = (1UL << 10))
  #define OW_RELEASE()  (GPIOB_BSRR = (1UL << 10))
  #define OW_READ()     ((GPIOB_IDR >> 10) & 1)
#else
  #define OW_LOW()      (GPIOA_BRR  = (1UL << 3))
  #define OW_RELEASE()  (GPIOA_BSRR = (1UL << 3))
  #define OW_READ()     ((GPIOA_IDR >> 3) & 1)
#endif

static void onewire_pin_setup(void)
{
#if OW_PIN_PB10
    RCC_APB2ENR |= (1UL << 3);                         /* IOPBEN */
    OW_RELEASE();
    /* PB10 = CRH bits 11:8. MODE=11 (50MHz out), CNF=01 (open-drain) -> 0x7 */
    GPIOB_CRH = (GPIOB_CRH & ~(0xFUL << 8)) | (0x7UL << 8);
#else
    RCC_APB2ENR |= (1UL << 2);                         /* IOPAEN */
    OW_RELEASE();
    /* PA3 = CRL bits 15:12 */
    GPIOA_CRL = (GPIOA_CRL & ~(0xFUL << 12)) | (0x7UL << 12);
#endif
}

/* Reset + presence (datasheet: 480µs low, дараа нь 60-240µs presence) */
u8 onewire_reset(void)
{
    u8 presence;
    OW_LOW();
    udelay(480);                 /* энэ хэсэгт interrupt орсон ч хор хөнөөлгүй (урт байж болно) */
    DisableInterrupts();
    OW_RELEASE();
    udelay(70);
    presence = (OW_READ() == 0);   /* мэдрэгч шугамыг 0 руу татсан бол байна */
    EnableInterrupts();
    udelay(410);
    return presence;
}

/* Time slot-ууд: зөвхөн богино цаг хатуу хэсэгт interrupt хаана (≤ 70µs) */
static void onewire_wbit(u8 val)
{
    DisableInterrupts();
    OW_LOW();
    if (val) {
        udelay(6);  OW_RELEASE(); EnableInterrupts(); udelay(64);
    } else {
        udelay(60); OW_RELEASE(); EnableInterrupts(); udelay(10);
    }
}

static u8 onewire_rbit(void)
{
    u8 b;
    DisableInterrupts();
    OW_LOW();
    udelay(3);
    OW_RELEASE();
    udelay(10);                  /* 15µs-ээс өмнө дээж авна */
    b = OW_READ();
    EnableInterrupts();
    udelay(53);
    return b;
}

void onewire_write(u8 v)
{
    u8 i;
    for (i = 0; i < 8; i++) { onewire_wbit(v & 1); v >>= 1; }   /* LSB эхэлж */
}

u8 onewire_read(void)
{
    u8 i, v = 0;
    for (i = 0; i < 8; i++) { v >>= 1; if (onewire_rbit()) v |= 0x80; }
    return v;
}

/* ---- DS1820 командууд ---- */
#define OW_READ_ROM   0x33
#define OW_SKIP_ROM   0xCC
#define DS_CONVERT_T  0x44
#define DS_READ_SCR   0xBE

u8 ds_init(void)
{
    u8 rom[8], i;
    onewire_pin_setup();
    g_ds_family = 0;
    if (!onewire_reset()) return 0;                 /* presence алга */
    onewire_write(OW_READ_ROM);                /* ганц төхөөрөмжтэй үед л хэрэглэнэ */
    for (i = 0; i < 8; i++) rom[i] = onewire_read();
    if (crc8_dallas(rom, 8) != 0) return 0;    /* ROM-ийн CRC буруу */
    g_ds_family = rom[0];                      /* 0x10 DS1820/DS18S20, 0x28 DS18B20 */
    return g_ds_family;
}

u8 ds_start_conversion(void)
{
    if (!onewire_reset()) return 0;
    onewire_write(OW_SKIP_ROM);
    onewire_write(DS_CONVERT_T);               /* ~750 ms хөрвүүлнэ */
    return 1;
}

u8 ds_read_temp(s32 *t100)
{
    u8 i, allzero = 1;
    s32 raw;
    if (!onewire_reset()) return TF_DS_ABSENT;
    onewire_write(OW_SKIP_ROM);
    onewire_write(DS_READ_SCR);
    for (i = 0; i < 9; i++) {
        g_ds_scratch[i] = onewire_read();
        if (g_ds_scratch[i]) allzero = 0;
    }
    /* 9 байтын CRC8 = 0 бол зөв. Бүгд 0 бол шугам 0-д гацсан -> алдаа */
    if (allzero || crc8_dallas(g_ds_scratch, 9) != 0) return TF_DS_CRC_ERR;

    raw = (s32)(((u32)g_ds_scratch[1] << 8) | g_ds_scratch[0]);
    if (raw & 0x8000) raw -= 65536L;           /* 16 бит sign-extend */

    if (g_ds_family == 0x28 || g_ds_family == 0x22) {
        *t100 = raw * 100 / 16;                /* DS18B20: 1 LSB = 1/16 °C */
    } else {
        /* DS1820: 1 LSB = 0.5 °C. Datasheet-ийн өндөр нарийвчлалын томъёо:
           T = TEMP_READ - 0.25 + (COUNT_PER_C - COUNT_REMAIN) / COUNT_PER_C
           TEMP_READ = 0.5 битийг хаясан утга                                 */
        u8 crem = g_ds_scratch[6], cpc = g_ds_scratch[7];
        s32 base = (raw & ~1L) * 50;           /* centi-°C */
        if (cpc) *t100 = base - 25 + ((s32)(cpc - crem) * 100) / cpc;
        else     *t100 = raw * 50;
    }
    return TF_TEMP_VALID;
}

/* ---------------- main_telemetry.c ---------------- */
/*
 * main_telemetry.c  —  B5 ЭЦСИЙН ПРОГРАМ: binary телеметр + CRC + resync
 * mikroC project: main_telemetry.c + hw.c + protocol.c
 *
 *  ┌──────────┐ ADC (PA4)  ┌──────────────────────────┐  USART1 PA9/PA10   ┌─────────┐ USB  ┌────────────────┐
 *  │ P1 потен-├───────────►│ STM32F107                │───────────────────►│ FT232RL ├─────►│ PC: Python     │
 *  │ циометр  │            │  TIM3: 1 ms timestamp    │◄───────────────────┤ USB-UART│◄─────┤ telemetry_pc.py│
 *  └──────────┘            │  TIM2: 1 µs (1-Wire)     │  TELEMETRY/STATUS  └─────────┘      │ CSV, график,   │
 *  ┌──────────┐ 1-Wire PB10│  protocol.c: CRC16,parser│  PING/SET_PERIOD                    │ loss, RTT      │
 *  │ DS1820   ├───────────►│                          │                                     └────────────────┘
 *  └──────────┘            └──────────────────────────┘
 *
 * MCU -> PC:  BOOT (асахад 1 удаа), TELEMETRY (period бүр), STATUS (1 сек бүр),
 *             PONG (PING-ийн хариу), ACK/NACK
 * PC -> MCU:  PING (RTT хэмжих), SET_PERIOD, RESET_CNT
 */

#define BAUD            115200      /* Хэмжилтэд: 9600 болон 115200-аар 2 удаа build хийнэ */
#define DEFAULT_PERIOD  100         /* ms; 0 = аль болох хурдан (throughput тест) */
#define RX_TIMEOUT_MS   20          /* хагас пакет ийм удаан гацвал "тасарсан" гэж үзнэ */
#define STATUS_PERIOD   1000
#define DS_CONV_MS      750

#define NACK_CRC        3
#define NACK_LEN        4
#define NACK_TIMEOUT    5

static proto_parser_t P;
static u8  txf[PROTO_MAX_FRAME];
static u16 tx_seq = 0;
static u32 tx_cnt = 0;
static u16 rx_ok = 0, rx_crc = 0, rx_len = 0, rx_tmo = 0;
static u16 period_ms = DEFAULT_PERIOD;

static s32 temp_c100 = 0;
static u8  temp_flags = 0;

/* Нэг пакет илгээх: seq болон timestamp-ийг автоматаар нэмнэ */
static void tx_frame(u8 type, u8 *pl, u8 plen)
{
    u8 n = proto_build(txf, type, tx_seq, millis(), pl, plen);
    uart_send_buf(txf, n);
    tx_seq = (tx_seq + 1) & 0xFFFF;
    tx_cnt++;
}

static void send_nack(u8 reason, u8 info)
{
    u8 pl[2];
    pl[0] = reason; pl[1] = info;
    tx_frame(T_NACK, pl, 2);
}

static void send_boot(void)
{
    u8 pl[17];
    put_u32(&pl[0],  g_hclk_khz);
    put_u32(&pl[4],  g_pclk1_khz);
    put_u32(&pl[8],  g_pclk2_khz);
    put_u32(&pl[12], g_baud);
    pl[16] = g_ds_family;
    tx_frame(T_BOOT, pl, 17);
}

static void send_status(void)
{
    u8 pl[14];
    put_u32(&pl[0],  tx_cnt);
    put_u16(&pl[4],  rx_ok);
    put_u16(&pl[6],  rx_crc);
    put_u16(&pl[8],  rx_len);
    put_u16(&pl[10], rx_tmo);
    put_u16(&pl[12], g_uart_ovr);
    tx_frame(T_STATUS, pl, 14);
}

static void send_telemetry(void)
{
    u8  pl[5];
    u16 adc = adc_sample_avg(4);           /* БОДИТ хэмжилт 1: ADC */
    put_u16(&pl[0], adc);
    put_u16(&pl[2], (u16)(temp_c100 & 0xFFFF));  /* БОДИТ хэмжилт 2: DS1820 */
    pl[4] = temp_flags;
    tx_frame(T_TELEMETRY, pl, 5);
}

/* PC-ээс ирсэн, CRC нь зөв пакетыг гүйцэтгэх */
static void handle_cmd(void)
{
    u8 ack;
    switch (P.type) {
    case T_PING:                          /* token-ийг яг хэвээр нь буцаана */
        if (P.plen != 4) { send_nack(NACK_BAD_PAYLOAD, P.type); break; }
        tx_frame(T_PONG, P.payload, 4);
        break;
    case T_SET_PERIOD:
        if (P.plen != 2) { send_nack(NACK_BAD_PAYLOAD, P.type); break; }
        period_ms = get_u16(P.payload);
        ack = T_SET_PERIOD; tx_frame(T_ACK, &ack, 1);
        break;
    case T_RESET_CNT:
        tx_cnt = 0; rx_ok = 0; rx_crc = 0; rx_len = 0; rx_tmo = 0;
        g_uart_ovr = 0; g_uart_fe = 0;
        ack = T_RESET_CNT; tx_frame(T_ACK, &ack, 1);
        break;
    default:
        send_nack(NACK_UNKNOWN_TYPE, P.type);
    }
}

static void process_parser_results(void)
{
    u8 r;
    while ((r = proto_parser_poll(&P)) != PR_NONE) {
        if (r == PR_OK)           { rx_ok++;  handle_cmd(); }
        else if (r == PR_CRC_ERR) { rx_crc++; send_nack(NACK_CRC, 0); }
        else if (r == PR_LEN_ERR) { rx_len++; send_nack(NACK_LEN, 0); }
    }
}

void main(void)
{
    u32 now, t_last_rx = 0, t_tel = 0, t_status = 0, t_ds = 0;
    u8  ds_state = 0;               /* 0 = хөрвүүлэлт эхлүүлэх, 1 = хүлээж байна */

    hw_clock_info();
    tick_init();
    uart_setup(BAUD);
    adc_setup();
    ds_init();
    proto_parser_reset(&P);

    send_boot();

    while (1) {
        now = millis();

        /* 1) PC-ээс ирсэн байтууд -> parser (resync автоматаар) */
        while (uart_available()) {
            proto_parser_feed(&P, uart_getc());
            process_parser_results();
            t_last_rx = millis();
        }
        /* 2) Тасарсан пакет: хагас фрейм RX_TIMEOUT_MS-ээс удаан гацвал */
        if (proto_parser_busy(&P) && (millis() - t_last_rx) > RX_TIMEOUT_MS) {
            proto_parser_timeout(&P);
            rx_tmo++;
            send_nack(NACK_TIMEOUT, 0);
            process_parser_results();
        }

        /* 3) DS1820: блоклохгүй state machine (750 ms хүлээлтэд бусад нь ажиллана) */
        if (ds_state == 0) {
            if (ds_start_conversion()) { ds_state = 1; t_ds = now; }
            else { temp_flags = TF_DS_ABSENT; t_ds = now; ds_state = 2; }
        } else if (ds_state == 1 && (now - t_ds) >= DS_CONV_MS) {
            temp_flags = ds_read_temp(&temp_c100);
            ds_state = 0;
        } else if (ds_state == 2 && (now - t_ds) >= 1000) {
            ds_state = 0;                 /* мэдрэгч алга: 1 сек тутам дахин оролдоно */
        }

        /* 4) Телеметр */
        if (period_ms == 0 || (now - t_tel) >= period_ms) {
            t_tel = now;
            send_telemetry();
        }

        /* 5) Статус */
        if ((now - t_status) >= STATUS_PERIOD) {
            t_status = now;
            send_status();
        }
    }
}

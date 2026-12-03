// telemetry_final.c  PHYS320 "Hemjiltiin telemetriin holboos" - etssiin firmware
// Samber: EasyMx PRO v7 + STM32F107VC, mikroC PRO for ARM
// Hemjilt hiihdee BAUD (9600 / 115200) ba PERIOD_MS (100 / 0 = burst)-iig solij
// dahin compile hiisen. Tovch: PD0 = daraagiin paket buruu CRC, PD1 = tasarhai (7 bait).
// UART1 PA9/PA10 (SW12.1-2 ON), ADC PA4 = ch4 (J8 -> PA4),
// DS18B20 PA3 (SW14.6 ON, SW14.5 OFF), tovchluur PD0, PD1
// Library Manager: UART, ADC, One_Wire
// Edit Project: 72 MHz scheme-iig Load Scheme hiisen baih yostoi!
#define BAUD        9600
#define PERIOD_MS   100      // 0 = burst (throughput hemjih), 100 = 100 ms tutam
#define ADC_CH      4
#define T_TYPE      0x01
#define P_TYPE      0x02
#define O_TYPE      0x03

// USE_IRQ 0 = interrupt-gui (polling) gorim: TIM2 chuluutei toolj, UART-iig
//             gol davtalt shalgana. Ene samber deer batalgaatai ajillana.
// USE_IRQ 1 = interrupt gorim (TIM2 + USART1 ISR). Turshilt hiih bol 1 bolgo.
#define USE_IRQ     0

volatile unsigned long ms_ticks = 0;
volatile unsigned char rx_ring[32];
volatile unsigned char rx_head = 0;
unsigned char rx_tail = 0;

unsigned char buf[44];
unsigned char no_pl[1];           // PONG-d payload baihgui
unsigned int  tx_seq = 0;
long          temp_c100 = 0;

#if USE_IRQ == 1
// ---------- Interrupt: 1 ms tutam ----------
void Timer2_ISR() iv IVT_INT_TIM2 ics ICS_AUTO {
    TIM2_SR = 0;                      // bugd tugiig tseverleh (UIF orno)
    ms_ticks++;
}

// ---------- Interrupt: UART-aar bait irehed ----------
void UART1_RX_ISR() iv IVT_INT_USART1 ics ICS_AUTO {
    unsigned long sr;
    unsigned char d;
    sr = USART1_SR;                   // 1) SR unshih
    d  = USART1_DR;                   // 2) DR unshih -> RXNE ba ORE tseverlegdene
    if (sr & 0x20) {                  // RXNE (bit 5): shine bait irsen
        rx_ring[rx_head] = d;
        rx_head = (rx_head + 1) & 31;
    }
}

void Timer2_Init() {
    RCC_APB1ENR.TIM2EN = 1;     // TIM2-d clock ogoh
    TIM2_CR1.CEN = 0;
    TIM2_PSC = 71;              // 72 MHz / 72 = 1 MHz
    TIM2_ARR = 999;             // 1 MHz / 1000 = 1 kHz
    NVIC_IntEnable(IVT_INT_TIM2);
    TIM2_DIER.UIE = 1;
    TIM2_CR1.CEN = 1;
}

void poll() { }                 // IRQ gorimd hiih zuil baihgui

#else
// ---------- Polling gorim ----------
// TIM2 = 1 MHz-eer (1 mks alham) chuluutei toolno, 65 536 mks = 65.5 ms tutam
// 0 bolj ergene. poll() funkts tooluuriin zoruug ms_ticks ruu nemne.
unsigned int  last_cnt = 0;
unsigned long us_acc = 0;

void Timer2_Init() {
    RCC_APB1ENR.TIM2EN = 1;     // TIM2-d clock ogoh
    TIM2_CR1.CEN = 0;
    TIM2_PSC = 71;              // 72 MHz / 72 = 1 MHz -> 1 mks
    TIM2_ARR = 0xFFFF;          // 0..65535 hurtel toolood ergene
    TIM2_EGR = 1;               // UG: PSC-g shuud huchintei bolgoh
    TIM2_CR1.CEN = 1;
    last_cnt = TIM2_CNT;
}

void poll() {
    unsigned int now, dt;
    // 1) Tsag: hed mks ongorsniig ms_ticks ruu nemeh
    now = TIM2_CNT;
    dt  = (now - last_cnt) & 0xFFFF;      // 16 bit ergeltiig zohitsuulna
    last_cnt = now;
    us_acc += dt;
    while (us_acc >= 1000) { us_acc -= 1000; ms_ticks++; }
    // 2) UART: irsen bait baival ring buffer ruu
    if (USART1_SR & 0x20) {               // RXNE
        rx_ring[rx_head] = USART1_DR;
        rx_head = (rx_head + 1) & 31;
    }
}
#endif

unsigned int crc16_ccitt(unsigned char *dp, unsigned int len) {   // 'data' = mikroC-iin nootsolson ug
    unsigned int crc = 0xFFFF;
    unsigned char i;
    while (len--) {
        crc ^= ((unsigned int)(*dp++)) << 8;
        for (i = 0; i < 8; i++) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc = crc << 1;
            crc &= 0xFFFF;
        }
    }
    return crc;
}

void put16(unsigned char *p, unsigned int v) {
    p[0] = v & 0xFF;  p[1] = (v >> 8) & 0xFF;
}
void put32(unsigned char *p, unsigned long v) {
    p[0] = v & 0xFF;          p[1] = (v >> 8) & 0xFF;
    p[2] = (v >> 16) & 0xFF;  p[3] = (v >> 24) & 0xFF;
}

// fault: 0 = hevi, 1 = buruu CRC, 2 = tasarhai
void send_packet(unsigned char type, unsigned int seq,
                 unsigned char *pl, unsigned char len, unsigned char fault) {
    unsigned char i, n;
    unsigned int crc;
    buf[0] = 0xAA;  buf[1] = 0x55;  buf[2] = type;  buf[3] = len;
    put16(&buf[4], seq);
    put32(&buf[6], ms_ticks);
    for (i = 0; i < len; i++) buf[10 + i] = pl[i];
    crc = crc16_ccitt(&buf[2], 8 + len);
    put16(&buf[10 + len], crc);
    n = 12 + len;
    if (fault == 1) buf[10 + len] ^= 0xFF;
    if (fault == 2) n = 7;
    for (i = 0; i < n; i++) {
        UART1_Write(buf[i]);       // bait ilgeeh (mikroC san)
        poll();                    // ilgeesnii daraa shuud shalgana
        while ((USART1_SR & 0x80) == 0) poll();   // TXE: daraagiin bait bichij boltol shalgasaar
    }
}

// ---------- DS18B20 (PA3) ----------
void ds_start() {
    Ow_Reset(&GPIOA_BASE, 3);
    Ow_Write(&GPIOA_BASE, 3, 0xCC);    // Skip ROM
    Ow_Write(&GPIOA_BASE, 3, 0x44);    // Convert T
}
void ds_read() {
    unsigned char lsb, msb;  long raw;
    Ow_Reset(&GPIOA_BASE, 3);
    Ow_Write(&GPIOA_BASE, 3, 0xCC);
    Ow_Write(&GPIOA_BASE, 3, 0xBE);    // Read Scratchpad
    lsb = Ow_Read(&GPIOA_BASE, 3);
    msb = Ow_Read(&GPIOA_BASE, 3);
    raw = ((long)msb << 8) | lsb;
    if (raw & 0x8000) raw -= 65536;
    temp_c100 = raw * 100 / 16;        // DS18B20 (family 0x28): 1 alham = 1/16 C
}

// ---------- PING huleen avah ----------
unsigned char pk_in[12];
unsigned char rx_n = 0;

void rx_byte(unsigned char b) {
    unsigned int seq, crc_rx;
    if (rx_n == 0 && b != 0xAA) return;
    if (rx_n == 1 && b != 0x55) { rx_n = (b == 0xAA); return; }
    pk_in[rx_n++] = b;
    if (rx_n < 12) return;
    rx_n = 0;
    crc_rx = pk_in[10] | ((unsigned int)pk_in[11] << 8);
    if (pk_in[2] == P_TYPE && pk_in[3] == 0 && crc16_ccitt(&pk_in[2], 8) == crc_rx) {
        seq = pk_in[4] | ((unsigned int)pk_in[5] << 8);
        send_packet(O_TYPE, seq, no_pl, 0, 0);     // PONG
    }
}

void main() {
    unsigned long t_send = 0, t_temp = 0, low1 = 0, low2 = 0;
    unsigned char pl[4], fault = 0, arm1 = 1, arm2 = 1, b1, b2, b;
    unsigned int adc, k;
    unsigned long sum;

    UART1_Init_Advanced(BAUD, _UART_8_BIT_DATA, _UART_NOPARITY,
                        _UART_ONE_STOPBIT, &_GPIO_MODULE_USART1_PA9_10);
    ADC_Set_Input_Channel(_ADC_CHANNEL_4);
    ADC1_Init();
    GPIO_Digital_Input(&GPIOD_BASE, _GPIO_PINMASK_0 | _GPIO_PINMASK_1);
    Delay_ms(100);
    UART1_Write_Text("TELEM v2");
    UART1_Write(13); UART1_Write(10);

    Timer2_Init();
#if USE_IRQ == 1
    USART1_CR1.RXNEIE = 1;              // bait irehed interrupt
    NVIC_IntEnable(IVT_INT_USART1);
    EnableInterrupts();
#endif

    // Ooriigoo shalgah: 10 ms-iin daraa ms_ticks osson uu?
    for (k = 0; k < 10; k++) { Delay_ms(1); poll(); }
    if (ms_ticks == 0) UART1_Write_Text("ALDAA: TIM2 ajillahgui");
    else               UART1_Write_Text("TIM2 OK");
    UART1_Write(13); UART1_Write(10);
    ds_start();  t_temp = ms_ticks;

    while (1) {
        poll();

        // 1) Ring buffer-t hursen bait buriig bolovsruulah
        while (rx_tail != rx_head) {
            b = rx_ring[rx_tail];
            rx_tail = (rx_tail + 1) & 31;
            rx_byte(b);
        }

        // 2) Tovchluur: darsan mochid daraagiin paketiig evdeh
        b1 = (GPIOD_IDR & 0x0001) != 0;     // PD0: 0-r bitiig maskalah
        b2 = (GPIOD_IDR & 0x0002) != 0;     // PD1: 1-r bitiig maskalah
        // Debounce: tovchluur 200 ms TASRALTGUI 0 baisnii daraa l dahin "beltgel" (arm)
        // bolno. Ingesneer daraltiin bounce, tavisnii daraah helbelzel toologdohgui.
        if (b1) low1 = ms_ticks; else if (ms_ticks - low1 >= 200) arm1 = 1;
        if (b2) low2 = ms_ticks; else if (ms_ticks - low2 >= 200) arm2 = 1;
        if (b1 && arm1) { fault = 1; arm1 = 0; }
        if (b2 && arm2) { fault = 2; arm2 = 0; }

        // 3) Temperatur: 750 ms ongorson, PING huleen avch baigaa bish bol unshih
        if (ms_ticks - t_temp >= 750 && rx_n == 0) {
            ds_read();  poll();  ds_start();  t_temp = ms_ticks;
        }

        // 4) Telemetr paket
        if (ms_ticks - t_send >= PERIOD_MS) {
            t_send = ms_ticks;
            sum = 0;
            for (k = 0; k < 8; k++) sum += ADC1_Get_Sample(ADC_CH);
            adc = sum / 8;
            put16(&pl[0], adc);
            put16(&pl[2], (unsigned int)(temp_c100 & 0xFFFF));
            send_packet(T_TYPE, tx_seq, pl, 4, fault);
            tx_seq = (tx_seq + 1) & 0xFFFF;
            fault = 0;
        }
    }
}

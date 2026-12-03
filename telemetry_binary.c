/* ХЭМЖИЛТИЙН ТЕЛЕМЕТРИЙН ХОЛБООС — хоёртын (binary) пакет, зөвхөн UART A
   EasyMx PRO v7, STM32F107VC 72 МГц, mikroC PRO for ARM
   Library Manager: ADC, UART, One_Wire
   UART A = USART1: PA9 (TX), PA10 (RX), 115200 бод, 8N1
            (1 start бит = 0, 8 өгөгдлийн бит, 1 stop бит = 1)

   ПАКЕТ (15 байт, их байт нь эхэлж):
     байт:  0    1    2    3-4   5-8   9-10  11-12  13-14
            AA   55   LEN  SEQ   TS    ADC   TEMP   CRC
     AA 55 = эхлэл (header)          LEN  = 10 (SEQ..TEMP байтын тоо)
     SEQ   = дугаар (0..65535)       TS   = хугацаа, мс
     ADC   = потенциометр (0..4095)  TEMP = температур, 0.1 °C (хасах байж болно)
     CRC   = CRC16-CCITT, 2..12 байт дээр
   жишээ: AA 55 0A 00 2A 00 00 30 39 08 00 00 EB DC CE
          SEQ=42, TS=12345 мс, ADC=2048, TEMP=235 (23.5 °C)

   ТЕРМИНАЛ (HEX горимд):
     73 ('s')        -> секунд тутам пакет илгээх / зогсоох
     74 ('t')        -> холбооны тест (PA9-PA10 loopback)
     AA 55 ...       -> пакет шалгаад хариулна: A0 = OK, A1 = тасарсан, A2 = CRC буруу */

volatile unsigned long ms = 0;    // хугацаа, мс
unsigned int adc = 0;             // потенциометр
long temp = 0;                    // температур, 0.1 °C

// ---------- 1. TIM2 нь 1 мс тутам дуудна ----------
void Timer2_ISR() iv IVT_INT_TIM2 {
  TIM2_SR.UIF = 0;
  ms = ms + 1;
}

// ---------- 2. CRC16-CCITT ----------
unsigned int crc16(unsigned char *d, int n) {
  unsigned int crc = 0xFFFF;
  int i, b;
  for (i = 0; i < n; i++) {
    crc = crc ^ (d[i] << 8);
    for (b = 0; b < 8; b++) {
      if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
      else              crc = crc << 1;
    }
  }
  return crc & 0xFFFF;
}

// ---------- 3. Пакет үүсгэх: тоо бүрийг байтад хуваана ----------
void make_packet(unsigned char *p, unsigned int seq) {
  unsigned long t = ms;
  unsigned int crc;
  p[0]  = 0xAA;        p[1]  = 0x55;                 // эхлэл
  p[2]  = 10;                                        // LEN
  p[3]  = seq >> 8;    p[4]  = seq;                  // SEQ  (2 байт)
  p[5]  = t >> 24;     p[6]  = t >> 16;              // TS   (4 байт)
  p[7]  = t >> 8;      p[8]  = t;
  p[9]  = adc >> 8;    p[10] = adc;                  // ADC  (2 байт)
  p[11] = temp >> 8;   p[12] = temp;                 // TEMP (2 байт)
  crc = crc16(p + 2, 11);
  p[13] = crc >> 8;    p[14] = crc;                  // CRC  (2 байт)
}

// ---------- 4. Пакет шалгах: 0 = OK, 1 = тасарсан/эхлэл буруу, 2 = CRC буруу ----------
int check_packet(unsigned char *p) {
  if (p[0] != 0xAA || p[1] != 0x55 || p[2] != 10) return 1;
  if (crc16(p + 2, 11) != p[13] * 256 + p[14]) return 2;
  return 0;
}

void send_packet(unsigned char *p) {
  int i;
  for (i = 0; i < 15; i++) UART1_Write(p[i]);
}

// ---------- 5. DS1820 ----------
void ds_start() {                                    // хэмжилт эхлүүлэх (750 мс)
  Ow_Reset(&GPIOE_BASE, 2);
  Ow_Write(&GPIOE_BASE, 2, 0xCC);
  Ow_Write(&GPIOE_BASE, 2, 0x44);
}

long ds_read() {                                     // 0.1 °C
  long low, high, raw;
  Ow_Reset(&GPIOE_BASE, 2);
  Ow_Write(&GPIOE_BASE, 2, 0xCC);
  Ow_Write(&GPIOE_BASE, 2, 0xBE);
  low  = Ow_Read(&GPIOE_BASE, 2);
  high = Ow_Read(&GPIOE_BASE, 2);
  raw = low + high * 256;
  if (raw > 32767) raw = raw - 65536;
  return raw * 5;                                    // 0.5 °C алхам
}

// ---------- 6. UART A тохируулах ----------
void uart_init(unsigned long baud) {
  UART1_Init_Advanced(baud, _UART_8_BIT_DATA, _UART_NOPARITY, _UART_ONE_STOPBIT,
                      &_GPIO_MODULE_USART1_PA9_10);
  Delay_ms(10);
  while (UART1_Data_Ready()) UART1_Read();           // хуучин байт цэвэрлэх
}

// ---------- 7. Холбооны тест: PA9 -> утас -> PA10 ----------
// Үр дүн r[] (7 байт): BB, хурд (1=9600, 2=115200), ok, crc_err, lost, хугацаа_мс (2 байт)
void link_test(unsigned long baud, unsigned char code, unsigned char *r) {
  unsigned char pkt[15], back[15];
  int k, i;
  unsigned char ok = 0, bad = 0, lost = 0;
  unsigned long start, wait, total;

  uart_init(baud);
  start = ms;
  for (k = 0; k < 200; k++) {
    make_packet(pkt, k);
    for (i = 0; i < 15; i++) {                       // байт илгээж, буцааж авна
      UART1_Write(pkt[i]);
      wait = ms;
      while (UART1_Data_Ready() == 0 && ms - wait < 5) { }
      if (UART1_Data_Ready() == 0) break;            // 5 мс-д ирээгүй
      back[i] = UART1_Read();
    }
    if (i < 15) lost++;
    else if (check_packet(back) == 0) ok++;
    else bad++;
  }
  total = ms - start;
  r[0] = 0xBB;  r[1] = code;  r[2] = ok;  r[3] = bad;  r[4] = lost;
  r[5] = total >> 8;  r[6] = total;
}

// ---------- 8. Үндсэн программ ----------
void main() {
  unsigned char pkt[15], rx[15], r1[7], r2[7], c, sending = 0;
  int n = 0, i;
  unsigned int seq = 0;
  unsigned long last = 0, last_rx = 0;

  uart_init(115200);
  ADC_Set_Input_Channel(_ADC_CHANNEL_10);            // PC0
  ADC1_Init();
  RCC_APB1ENR.TIM2EN = 1;                            // 72 МГц / 72 / 1000 = 1 кГц
  TIM2_PSC = 71;
  TIM2_ARR = 999;
  TIM2_DIER.UIE = 1;
  TIM2_CR1.CEN = 1;
  NVIC_IntEnable(IVT_INT_TIM2);
  EnableInterrupts();
  ds_start();

  while (1) {
    // (а) секунд тутам пакет илгээх
    if (sending == 1 && ms - last >= 1000) {
      last = ms;
      adc  = ADC1_Get_Sample(10);
      temp = ds_read();
      ds_start();
      make_packet(pkt, seq);
      send_packet(pkt);
      seq = seq + 1;
    }

    // (б) пакет дундаа 100 мс зогсвол тасарсан гэж үзнэ
    if (n > 0 && ms - last_rx > 100) {
      UART1_Write(0xA1);
      n = 0;
    }

    // (в) терминалаас байт ирсэн эсэх
    if (UART1_Data_Ready() == 0) continue;
    c = UART1_Read();
    last_rx = ms;

    if (n == 0) {                                    // пакетийн гадна байна
      if (c == 0xAA) { rx[0] = c; n = 1; }           // пакет эхэлж байна
      else if (c == 's') sending = 1 - sending;
      else if (c == 't') {
        // RX switch (PA10)-ийг унтраагаад PA9-PA10-ийг утсаар холбох хүртэл хүлээнэ
        while (UART1_Data_Ready() == 0) { UART1_Write(0x00); Delay_ms(300); }
        adc = ADC1_Get_Sample(10);
        link_test(9600, 1, r1);
        link_test(115200, 2, r2);
        uart_init(115200);
        for (i = 0; i < 7; i++) UART1_Write(r1[i]);
        for (i = 0; i < 7; i++) UART1_Write(r2[i]);
        Delay_ms(5000);                              // утсаа салгах хугацаа
        uart_init(115200);
      }
    }
    else {                                           // пакет цуглуулж байна
      rx[n] = c;
      n = n + 1;
      if (n == 15) {
        UART1_Write(0xA0 + check_packet(rx));        // A0 / A1 / A2
        n = 0;
      }
    }
  }
}

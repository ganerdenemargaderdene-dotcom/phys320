/* ХЭМЖИЛТИЙН ТЕЛЕМЕТРИЙН ХОЛБООС — зөвхөн UART A (USART1: PA9 TX, PA10 RX)
   EasyMx PRO v7, STM32F107VC 72 МГц, mikroC PRO for ARM
   Library Manager: ADC, UART, One_Wire, Sprint, C_String, C_Stdlib

   UART: 8N1 — 1 start бит (0), 8 өгөгдлийн бит, 1 stop бит (1). Нэг тэмдэгт = 10 бит.

   ПАКЕТ: талбар бүр тогтмол урттай, нийт 34 тэмдэгт + \r\n = 36 байт
     $25,00042,00012345,2048,+0235*XXXX
     |  |  |     |        |    |     |
     |  |  |     |        |    |     +-- [30..33] CRC16, 16-тын 4 тэмдэгт
     |  |  |     |        |    +-------- [24..28] TEMP, 0.1 °C (+0235 = 23.5 °C)
     |  |  |     |        +------------- [19..22] ADC, 0..4095
     |  |  |     +---------------------- [10..17] TS, мс
     |  |  +---------------------------- [4..8]   SEQ, дугаар
     |  +------------------------------- [1..2]   LEN = 25 (өгөгдлийн хэсгийн урт)
     +---------------------------------- [0]      '$' эхлэл
   CRC-г [1..28] тэмдэгт дээр тооцно ('$' ба '*'-ийн хооронд).

   ТЕРМИНАЛ (115200 бод, "Append CR"):
     s      -> секунд тутам пакет илгээх / зогсоох
     t      -> холбооны тест (доорх заавар)
     $...   -> пакет шалгаад OK / ERR CUT / ERR CRC гэж хариулна                     */

volatile unsigned long ms = 0;    // хугацаа, мс
unsigned int adc = 0;             // потенциометр
long temp = 0;                    // температур, 0.1 °C

// ---------- 1. TIM2 нь 1 мс тутам дуудна ----------
void Timer2_ISR() iv IVT_INT_TIM2 {
  TIM2_SR.UIF = 0;
  ms = ms + 1;
}

// ---------- 2. CRC16-CCITT ----------
unsigned int crc16(char *text, int n) {
  unsigned int crc = 0xFFFF;
  int i, b;
  for (i = 0; i < n; i++) {
    crc = crc ^ (text[i] << 8);
    for (b = 0; b < 8; b++) {
      if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
      else              crc = crc << 1;
    }
  }
  return crc & 0xFFFF;
}

// ---------- 3. Пакет үүсгэх (талбар бүр тогтмол урттай) ----------
void make_packet(char *pkt, unsigned long seq) {
  char sign = '+';
  long t = temp;
  if (t < 0) { sign = '-'; t = -t; }
  sprintf(pkt, "$25,%05lu,%08lu,%04u,%c%04ld", seq % 100000, ms % 100000000, adc, sign, t);
  sprintf(pkt + 29, "*%04X\r\n", crc16(pkt + 1, 28));
}

// ---------- 4. Пакет шалгах: 0 = OK, 1 = тасарсан, 2 = CRC буруу ----------
int check_packet(char *pkt) {
  char crc_text[5];
  if (strlen(pkt) != 34) return 1;                     // урт буруу
  if (pkt[0] != '$' || pkt[29] != '*') return 1;       // эхлэл, тусгаарлагч
  if (atoi(pkt + 1) != 25) return 1;                   // LEN талбар
  sprintf(crc_text, "%04X", crc16(pkt + 1, 28));       // CRC-г дахин тооцох
  if (strcmp(crc_text, pkt + 30) != 0) return 2;       // ирсэнтэй харьцуулах
  return 0;
}

// ---------- 5. DS1820 ----------
void ds_start() {                                      // хэмжилт эхлүүлэх (750 мс)
  Ow_Reset(&GPIOE_BASE, 2);
  Ow_Write(&GPIOE_BASE, 2, 0xCC);
  Ow_Write(&GPIOE_BASE, 2, 0x44);
}

long ds_read() {                                       // 0.1 °C
  long low, high, raw;
  Ow_Reset(&GPIOE_BASE, 2);
  Ow_Write(&GPIOE_BASE, 2, 0xCC);
  Ow_Write(&GPIOE_BASE, 2, 0xBE);
  low  = Ow_Read(&GPIOE_BASE, 2);
  high = Ow_Read(&GPIOE_BASE, 2);
  raw = low + high * 256;
  if (raw > 32767) raw = raw - 65536;
  return raw * 5;                                      // 0.5 °C алхам
}

// ---------- 6. UART A-г өгсөн хурдаар тохируулах ----------
void uart_init(unsigned long baud) {
  UART1_Init_Advanced(baud, _UART_8_BIT_DATA, _UART_NOPARITY, _UART_ONE_STOPBIT,
                      &_GPIO_MODULE_USART1_PA9_10);
  Delay_ms(10);
  while (UART1_Data_Ready()) UART1_Read();             // хуучин байт цэвэрлэх
}

// ---------- 7. Холбооны тест: PA9 -> утас -> PA10 (loopback) ----------
void link_test(unsigned long baud, char *result) {
  char pkt[40], back[40];
  int k, i;
  unsigned long ok = 0, bad = 0, lost = 0, start, wait, total;

  uart_init(baud);
  start = ms;
  for (k = 0; k < 200; k++) {
    make_packet(pkt, k);
    for (i = 0; i < 36; i++) {                         // байт бүрийг илгээж, буцааж авна
      UART1_Write(pkt[i]);
      wait = ms;
      while (UART1_Data_Ready() == 0 && ms - wait < 5) { }
      if (UART1_Data_Ready() == 0) break;              // 5 мс-д ирээгүй
      back[i] = UART1_Read();
    }
    if (i < 36) lost++;
    else {
      back[34] = 0;                                    // \r\n-ийг хасах
      if (check_packet(back) == 0) ok++;
      else bad++;
    }
  }
  total = ms - start;
  sprintf(result, "%lu baud: ok=%lu crc_err=%lu lost=%lu loss=%lu%% "
                  "throughput=%lu B/s rtt=%lu.%lu ms\r\n",
          baud, ok, bad, lost, lost * 100 / 200,
          ok * 36 * 1000 / total,
          total / 200, (total * 10 / 200) % 10);
}

// ---------- 8. Үндсэн программ ----------
void main() {
  char pkt[40], line[40], r1[100], r2[100], c, sending = 0;
  int n = 0, result;
  unsigned long seq = 0, last = 0;

  uart_init(115200);
  ADC_Set_Input_Channel(_ADC_CHANNEL_10);              // PC0
  ADC1_Init();
  RCC_APB1ENR.TIM2EN = 1;                              // 72 МГц / 72 / 1000 = 1 кГц
  TIM2_PSC = 71;
  TIM2_ARR = 999;
  TIM2_DIER.UIE = 1;
  TIM2_CR1.CEN = 1;
  NVIC_IntEnable(IVT_INT_TIM2);
  EnableInterrupts();
  ds_start();
  UART1_Write_Text("READY: s = send, t = test\r\n");

  while (1) {
    // (а) секунд тутам пакет илгээх
    if (sending == 1 && ms - last >= 1000) {
      last = ms;
      adc  = ADC1_Get_Sample(10);
      temp = ds_read();
      ds_start();
      make_packet(pkt, seq);
      UART1_Write_Text(pkt);
      seq = seq + 1;
    }

    // (б) терминалаас ирсэн тэмдэгтийг мөр болгон цуглуулах
    if (UART1_Data_Ready() == 0) continue;
    c = UART1_Read();
    if (c == '$') n = 0;                               // шинэ пакет -> resync
    if (c != '\r' && c != '\n') {
      if (n < 39) { line[n] = c; n = n + 1; }
      continue;
    }
    line[n] = 0;
    n = 0;

    if (line[0] == 's') sending = 1 - sending;

    else if (line[0] == 't') {
      UART1_Write_Text("RX switch (PA10)-g untraagaad PA9-PA10-g utsaar holbo\r\n");
      while (UART1_Data_Ready() == 0) {                // утас холбогдох хүртэл хүлээх
        UART1_Write('.');
        Delay_ms(300);
      }
      adc = ADC1_Get_Sample(10);
      link_test(9600, r1);
      link_test(115200, r2);
      uart_init(115200);
      UART1_Write_Text("\r\nRESULT\r\n");
      UART1_Write_Text(r1);
      UART1_Write_Text(r2);
      UART1_Write_Text("Utsaa salgaad RX switch-ee asaa\r\n");
      Delay_ms(5000);
      uart_init(115200);
    }

    else if (line[0] == '$') {
      result = check_packet(line);
      if (result == 0) UART1_Write_Text("OK\r\n");
      if (result == 1) UART1_Write_Text("ERR CUT\r\n");
      if (result == 2) UART1_Write_Text("ERR CRC\r\n");
    }
  }
}

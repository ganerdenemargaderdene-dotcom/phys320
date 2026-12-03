/* ХЭМЖИЛТИЙН ТЕЛЕМЕТРИЙН ХОЛБООС — хамгийн энгийн хувилбар
   Самбар: EasyMx PRO v7, STM32F107VC (72 МГц).  Хөрвүүлэгч: mikroC PRO for ARM
   Library Manager: ADC, UART, One_Wire, Sprint, C_String, C_Stdlib

   ПАКЕТ:   $LEN,SEQ,TS,ADC,TEMP*CRC
   жишээ:   $17,42,12345,2048,235*C9B5
            LEN  = эхний ','-ээс '*' хүртэлх өгөгдлийн урт (энд 17)
            SEQ  = дугаар,  TS = мс,  ADC = 0..4095,  TEMP = 0.1 °C (235 = 23.5 °C)
            CRC  = CRC16, '$' ба '*' хоёрын хоорондох текст дээр

   ТЕРМИНАЛ (115200 бод, "Append CR" асаалттай):
            s     -> секунд тутам пакет илгээх / зогсоох
            t     -> холбооны тест (PB10 ба PB11-ийг утсаар холбоно)
            $...  -> пакет илгээвэл MCU шалгаад OK / ERR CUT / ERR CRC гэж хариулна */

volatile unsigned long ms = 0;   // хугацаа, мс (volatile: тасалдал өөрчилдөг)
unsigned int  adc = 0;           // потенциометрийн утга
long          temp = 0;          // температур, 0.1 °C

// ---------- 1. Цаг: TIM2 нь 1 мс тутам энэ функцийг дуудна ----------
void Timer2_ISR() iv IVT_INT_TIM2 {
  TIM2_SR.UIF = 0;
  ms = ms + 1;
}

// ---------- 2. CRC16 тооцох ----------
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

// ---------- 3. Пакет үүсгэх ----------
void make_packet(char *pkt, unsigned long seq) {
  char body[40];
  sprintf(body, "%lu,%lu,%u,%ld", seq, ms, adc, temp);           // өгөгдөл
  sprintf(pkt, "$%02d,%s", strlen(body), body);                  // + header, LEN
  sprintf(pkt + strlen(pkt), "*%04X\r\n", crc16(pkt + 1, strlen(pkt) - 1));  // + CRC
}

// ---------- 4. Пакет шалгах: 0 = OK, 1 = тасарсан, 2 = CRC буруу ----------
int check_packet(char *pkt) {
  char crc_text[5];
  int n = strlen(pkt);                          // жишээ: 26 тэмдэгт

  if (pkt[0] != '$') return 1;
  if (n != atoi(pkt + 1) + 9) return 1;         // $ + 2 + , + LEN + * + 4 = LEN + 9

  sprintf(crc_text, "%04X", crc16(pkt + 1, n - 6));   // CRC-г дахин тооцох
  if (strcmp(crc_text, pkt + n - 4) != 0) return 2;   // ирсэн CRC-тэй харьцуулах
  return 0;
}

// ---------- 5. DS1820 температур мэдрэгч ----------
void ds_start() {                               // хэмжилт эхлүүлэх (750 мс үргэлжилнэ)
  Ow_Reset(&GPIOE_BASE, 2);
  Ow_Write(&GPIOE_BASE, 2, 0xCC);
  Ow_Write(&GPIOE_BASE, 2, 0x44);
}

long ds_read() {                                // үр дүн унших, 0.1 °C
  long low, high, raw;
  Ow_Reset(&GPIOE_BASE, 2);
  Ow_Write(&GPIOE_BASE, 2, 0xCC);
  Ow_Write(&GPIOE_BASE, 2, 0xBE);
  low  = Ow_Read(&GPIOE_BASE, 2);
  high = Ow_Read(&GPIOE_BASE, 2);
  raw = low + high * 256;
  if (raw > 32767) raw = raw - 65536;           // хасах температур
  return raw * 5;                               // 1 алхам = 0.5 °C = 5 × 0.1 °C
}

// ---------- 6. Холбооны тест: PB10 -> утас -> PB11 ----------
void link_test(unsigned long baud) {
  char pkt[50], back[50], text[120];
  int k, i, n;
  unsigned long ok = 0, bad = 0, lost = 0, bytes = 0, start, wait, total;

  UART3_Init_Advanced(baud, _UART_8_BIT_DATA, _UART_NOPARITY, _UART_ONE_STOPBIT,
                      &_GPIO_MODULE_USART3_PB10_11);
  Delay_ms(10);
  start = ms;

  for (k = 0; k < 200; k++) {                   // 200 пакет илгээнэ
    make_packet(pkt, k);
    n = strlen(pkt);
    for (i = 0; i < n; i++) {                   // байт бүрийг илгээж, буцааж хүлээж авна
      UART3_Write(pkt[i]);
      wait = ms;
      while (UART3_Data_Ready() == 0 && ms - wait < 5) { }
      if (UART3_Data_Ready() == 0) break;       // 5 мс-д ирээгүй
      back[i] = UART3_Read();
    }
    if (i < n) lost++;                          // дутуу ирсэн
    else {
      back[n - 2] = 0;                          // \r\n-ийг хасах
      if (check_packet(back) == 0) { ok++; bytes = bytes + n; }
      else bad++;
    }
  }
  total = ms - start;                           // 200 пакетын нийт хугацаа, мс

  sprintf(text, "LINK %lu: sent=200 ok=%lu crc_err=%lu lost=%lu loss=%lu%% "
                "throughput=%lu B/s rtt=%lu.%lu ms\r\n",
          baud, ok, bad, lost, lost * 100 / 200,
          bytes * 1000 / total,                 // зөв байт / секунд
          total / 200, (total * 10 / 200) % 10);  // дундаж RTT
  UART1_Write_Text(text);
}

// ---------- 7. Үндсэн программ ----------
void main() {
  char pkt[50], line[50], c, sending = 0;
  int n = 0, result;
  unsigned long seq = 0, last = 0;

  UART1_Init_Advanced(115200, _UART_8_BIT_DATA, _UART_NOPARITY, _UART_ONE_STOPBIT,
                      &_GPIO_MODULE_USART1_PA9_10);
  ADC_Set_Input_Channel(_ADC_CHANNEL_10);      // PC0 = аналог оролт
  ADC1_Init();
  RCC_APB1ENR.TIM2EN = 1;                       // TIM2: 72 МГц / 72 / 1000 = 1 кГц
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
      adc  = ADC1_Get_Sample(10);               // PC0
      temp = ds_read();
      ds_start();                               // дараагийн хэмжилт
      make_packet(pkt, seq);
      UART1_Write_Text(pkt);
      seq = seq + 1;
    }

    // (б) терминалаас тэмдэгт ирвэл мөр болгон цуглуулах
    if (UART1_Data_Ready()) {
      c = UART1_Read();
      if (c == '$') n = 0;                      // шинэ пакет -> дахин эхлэх (resync)
      if (c != '\r' && c != '\n') {
        if (n < 49) { line[n] = c; n++; }
        continue;
      }
      line[n] = 0;                              // мөр дууслаа
      if (n == 0) continue;

      if (line[0] == 's') sending = 1 - sending;
      else if (line[0] == 't') {
        adc = ADC1_Get_Sample(10);
        link_test(9600);
        link_test(115200);
      }
      else {
        result = check_packet(line);
        if (result == 0) UART1_Write_Text("OK\r\n");
        if (result == 1) UART1_Write_Text("ERR CUT\r\n");
        if (result == 2) UART1_Write_Text("ERR CRC\r\n");
      }
      n = 0;
    }
  }
}

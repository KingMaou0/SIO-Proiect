/*
 * NOD 2 - Arduino Uno R3 - Statie de paza
 * nRF24L01+ (RX + ecou ACK) + LCD1602 paralel pe 4 biti + Buzzer
 *
 *
 * Pini:
 *   PB0 = D8   CSN nRF24        PC0..PC3 = A0..A3  LCD D4..D7
 *   PB2 = D10  SS hardware      PC4 = A4  LCD RS
 *              (neconectat,     PC5 = A5  LCD E
 *               iesire HIGH)    LCD RW -> GND
 *   PB3 = D11  MOSI             PD5 = D5  buzzer
 *   PB4 = D12  MISO             PD7 = D7  CE nRF24
 *   PB5 = D13  SCK
 *   UART 9600 baud pentru jurnal pe PC
 *
 * Protocol: primim pachet de 32 octeti (text + octetul 31 = secventa),
 * il trimitem inapoi identic (ecou = ACK). Daca Nod 1 n-a prins ecoul si
 * retrimite acelasi pachet, doar raspundem iar, fara sa mai pornim alarma.
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdint.h>

// pini
#define NRF_CSN  PB0
#define SS_HW    PB2
#define NRF_CE   PD7
#define BUZ      PD5

#define LCD_RS   PC4
#define LCD_E    PC5

const uint8_t ADRESA_RF[5] = {'0', '0', '0', '0', '1'};
const char HANDSHAKE[]     = "Alex te bat cu LCD-ul paralel!";

// intarzieri
void pauza_ms(uint16_t ms) {
  while (ms--) _delay_ms(1);
}
void pauza_us(uint16_t us) {
  while (us--) _delay_us(1);
}

// siruri
uint8_t incepe_cu(const char *s, const char *prefix) {
  while (*prefix)
    if (*s++ != *prefix++) return 0;
  return 1;
}
uint8_t egale(const char *a, const char *b) {
  while (*a && *b)
    if (*a++ != *b++) return 0;
  return *a == *b;
}

// LCD1602 (HD44780, 4 biti)
void lcd_puls_e() {
  PORTC |= (1 << LCD_E);
  pauza_us(2);
  PORTC &= ~(1 << LCD_E);
  pauza_us(50);              // o comanda normala dureaza ~37 us
}
void lcd_nibble(uint8_t n) {
  PORTC = (PORTC & 0xF0) | (n & 0x0F);   // schimbam doar PC0..PC3, RS si E raman
  lcd_puls_e();
}
void lcd_octet(uint8_t v, uint8_t e_date) {
  if (e_date) PORTC |= (1 << LCD_RS);
  else        PORTC &= ~(1 << LCD_RS);
  lcd_nibble(v >> 4);        // intai partea de sus
  lcd_nibble(v & 0x0F);      // apoi cea de jos
}
void lcd_comanda(uint8_t c) {
  lcd_octet(c, 0);
  if (c == 0x01 || c == 0x02) pauza_ms(2);   // clear / home dureaza ~1.5 ms
}
void lcd_char(char c) {
  lcd_octet((uint8_t)c, 1);
}
void lcd_text(const char *s) {
  while (*s) lcd_char(*s++);
}
void lcd_cursor(uint8_t col, uint8_t rand) {
  lcd_comanda((rand == 0 ? 0x80 : 0xC0) | col);
}
void lcd_doua_linii(const char *l1, const char *l2) {
  lcd_comanda(0x01);
  lcd_cursor(0, 0); lcd_text(l1);
  lcd_cursor(0, 1); lcd_text(l2);
}
// afiseaza "UID: 76 4B 2E 03" pe randul 2 (uid8 = 8 caractere hex lipite)
void lcd_eveniment(const char *titlu, const char *uid8) {
  lcd_comanda(0x01);
  lcd_cursor(0, 0); lcd_text(titlu);
  lcd_cursor(0, 1); lcd_text("UID: ");
  for (uint8_t i = 0; i < 8 && uid8[i]; i++) {
    lcd_char(uid8[i]);
    if ((i & 1) && i < 7) lcd_char(' ');
  }
}

void lcd_init() {
  DDRC |= 0x3F;              // PC0..PC5 iesiri
  PORTC &= ~0x3F;
  pauza_ms(50);              // HD44780 vrea >40 ms dupa alimentare

  // secventa din datasheet pt trecere in 4 biti
  lcd_nibble(0x03); pauza_ms(5);
  lcd_nibble(0x03); pauza_us(150);
  lcd_nibble(0x03); pauza_us(150);
  lcd_nibble(0x02); pauza_us(150);

  lcd_comanda(0x28);         // 4 biti, 2 randuri, font 5x8
  lcd_comanda(0x0C);         // display ON, fara cursor
  lcd_comanda(0x06);         // cursorul merge la dreapta
  lcd_comanda(0x01);         // clear
}

// UART (doar TX)
void uart_init() {
  UBRR0 = 103;                                // 16MHz / (16 * 9600) - 1
  UCSR0B = (1 << TXEN0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);     
}
void uart_char(char c) {
  while (!(UCSR0A & (1 << UDRE0)));
  UDR0 = c;
}
void uart_text(const char *s) {
  while (*s) uart_char(*s++);
}
void uart_linie(const char *s) {
  uart_text(s);
  uart_text("\r\n");
}
void uart_numar(uint16_t v) {
  char t[5];
  uint8_t n = 0;
  do { t[n++] = '0' + v % 10; v /= 10; } while (v);
  while (n) uart_char(t[--n]);
}

// SPI master
void spi_init() {
  // D10 trebuie iesire, altfel daca pica pe LOW SPI-ul trece singur in slave
  DDRB |= (1 << NRF_CSN) | (1 << SS_HW) | (1 << PB3) | (1 << PB5);
  DDRB &= ~(1 << PB4);
  PORTB |= (1 << NRF_CSN) | (1 << SS_HW);
  SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR0);   // master, mod 0, 1 MHz
}
uint8_t spi(uint8_t b) {
  SPDR = b;
  while (!(SPSR & (1 << SPIF)));
  return SPDR;
}

// buzzer 
void bip(uint16_t ms) {
  PORTD |= (1 << BUZ);
  pauza_ms(ms);
  PORTD &= ~(1 << BUZ);
}
void sirena() {              // 10 x 300 ms = 3 secunde
  for (uint8_t i = 0; i < 10; i++) {
    PORTD |= (1 << BUZ);  pauza_ms(150);
    PORTD &= ~(1 << BUZ); pauza_ms(150);
  }
}

// nRF24L01+
#define NRF_CONFIG      0x00
#define NRF_EN_AA       0x01
#define NRF_EN_RXADDR   0x02
#define NRF_SETUP_AW    0x03
#define NRF_SETUP_RETR  0x04
#define NRF_RF_CH       0x05
#define NRF_RF_SETUP    0x06
#define NRF_STATUS      0x07
#define NRF_RX_ADDR_P0  0x0A
#define NRF_TX_ADDR     0x10
#define NRF_RX_PW_P0    0x11
#define NRF_FIFO_STATUS 0x17

#define CMD_R_RX_PAYLOAD 0x61
#define CMD_W_TX_PAYLOAD 0xA0
#define CMD_FLUSH_TX     0xE1
#define CMD_FLUSH_RX     0xE2
#define CMD_NOP          0xFF

#define CFG_TX  0x0E
#define CFG_RX  0x0F

void ce(uint8_t on) { if (on) PORTD |= (1 << NRF_CE); else PORTD &= ~(1 << NRF_CE); }

void nrf_scrie(uint8_t reg, uint8_t val) {
  PORTB &= ~(1 << NRF_CSN);
  spi(0x20 | reg);
  spi(val);
  PORTB |= (1 << NRF_CSN);
}
void nrf_scrie_buf(uint8_t reg, const uint8_t *b, uint8_t n) {
  PORTB &= ~(1 << NRF_CSN);
  spi(0x20 | reg);
  for (uint8_t i = 0; i < n; i++) spi(b[i]);
  PORTB |= (1 << NRF_CSN);
}
uint8_t nrf_citeste(uint8_t reg) {
  PORTB &= ~(1 << NRF_CSN);
  spi(reg & 0x1F);
  uint8_t v = spi(CMD_NOP);
  PORTB |= (1 << NRF_CSN);
  return v;
}
uint8_t nrf_comanda(uint8_t c) {
  PORTB &= ~(1 << NRF_CSN);
  uint8_t status = spi(c);
  PORTB |= (1 << NRF_CSN);
  return status;
}

void nrf_init_rx() {
  DDRD |= (1 << NRF_CE);
  ce(0);
  pauza_ms(100);

  nrf_scrie(NRF_CONFIG, 0x00);
  pauza_ms(5);
  nrf_scrie(NRF_EN_AA, 0x00);        // fara auto-ACK hardware
  nrf_scrie(NRF_EN_RXADDR, 0x01);    // pipe 0
  nrf_scrie(NRF_SETUP_AW, 0x03);     // adrese de 5 octeti
  nrf_scrie(NRF_SETUP_RETR, 0x00);
  nrf_scrie(NRF_RF_CH, 76);          // 2476 MHz
  nrf_scrie(NRF_RF_SETUP, 0x26);     // 250 kbps, 0 dBm
  nrf_scrie_buf(NRF_TX_ADDR, ADRESA_RF, 5);
  nrf_scrie_buf(NRF_RX_ADDR_P0, ADRESA_RF, 5);
  nrf_scrie(NRF_RX_PW_P0, 32);
  nrf_comanda(CMD_FLUSH_TX);
  nrf_comanda(CMD_FLUSH_RX);
  nrf_scrie(NRF_STATUS, 0x70);
  nrf_scrie(NRF_CONFIG, CFG_RX);
  pauza_ms(5);
  ce(1);                             // CE sus = asculta continuu
}

uint8_t nrf_are_pachet() {
  return !(nrf_citeste(NRF_FIFO_STATUS) & 0x01);   // RX_EMPTY = 0
}

void nrf_citeste_pachet(uint8_t *p) {
  PORTB &= ~(1 << NRF_CSN);
  spi(CMD_R_RX_PAYLOAD);
  for (uint8_t i = 0; i < 32; i++) p[i] = spi(CMD_NOP);
  PORTB |= (1 << NRF_CSN);
  nrf_scrie(NRF_STATUS, 0x40);       // sterge RX_DR
}

// trimite pachetul inapoi la Nod 1 si revine pe receptie
void nrf_trimite_ecou(const uint8_t *p) {
  pauza_ms(3);                       // ii lasam lui Nod 1 timp sa treaca pe RX
  ce(0);
  nrf_scrie(NRF_CONFIG, CFG_TX);
  pauza_us(150);
  nrf_comanda(CMD_FLUSH_TX);
  nrf_scrie(NRF_STATUS, 0x70);

  PORTB &= ~(1 << NRF_CSN);
  spi(CMD_W_TX_PAYLOAD);
  for (uint8_t i = 0; i < 32; i++) spi(p[i]);
  PORTB |= (1 << NRF_CSN);

  ce(1);
  pauza_us(20);
  ce(0);

  for (uint16_t t = 0; t < 1000; t++) {
    if (nrf_comanda(CMD_NOP) & 0x20) break;      // TX_DS
    pauza_us(10);
  }
  nrf_scrie(NRF_STATUS, 0x70);

  nrf_scrie(NRF_CONFIG, CFG_RX);     // inapoi pe receptie
  ce(1);
  pauza_us(150);
}

// program principal
int main(void) {
  DDRD |= (1 << BUZ);
  PORTD &= ~(1 << BUZ);

  lcd_init();
  lcd_doua_linii("Statie Receptie", "Initializare...");

  uart_init();
  spi_init();
  pauza_ms(400);
  uart_linie("");
  uart_linie("=== NOD 2: STATIE DE PAZA ===");
  bip(120);

  nrf_init_rx();
  if (nrf_citeste(NRF_CONFIG) == CFG_RX) {
    uart_linie("[OK] Receptor pe canalul 76, 250 kbps. Astept Nod 1...");
    lcd_doua_linii("Receptor Activ", "Astept Nod 1...");
  } else {
    uart_linie("[EROARE] Radioul nu raspunde, verifica firele SPI!");
    lcd_doua_linii("EROARE RADIO!", "Verifica SPI");
  }

  uint16_t nr_evenimente = 0;
  uint8_t ultima_secv = 0;
  uint8_t conectat = 0;

  while (1) {
    if (!nrf_are_pachet()) continue;

    uint8_t pachet[32];
    nrf_citeste_pachet(pachet);
    nrf_trimite_ecou(pachet);          // ACK cat mai repede, apoi ne ocupam de el

    uint8_t secv = pachet[31];
    pachet[31] = 0;                    // de aici pachetul e doar un text
    const char *mesaj = (const char *)pachet;

    // handshake (secventa 0)
    if (secv == 0 && egale(mesaj, HANDSHAKE)) {
      ultima_secv = 0;                 // Nod 1 a pornit din nou, numaram de la capat
      if (!conectat) {
        conectat = 1;
        uart_linie("[CONECTAT] Handshake confirmat cu Nod 1!");
        uart_linie("");
        lcd_doua_linii("Nod 1 Conectat!", "Astept carduri..");
        bip(80);
      }
      continue;
    }

    // retrimitere a unui mesaj deja primit -> am dat ecoul, nu mai facem nimic
    if (secv == ultima_secv) continue;
    ultima_secv = secv;
    conectat = 1;

    nr_evenimente++;
    uart_text("RX #"); uart_numar(nr_evenimente);
    uart_text(" <- "); uart_linie(mesaj);

    if (incepe_cu(mesaj, "ACCES PERMIS: ")) {
      uart_linie("    [OK] Acces permis -> bip confirmare.");
      lcd_eveniment("ACCES PERMIS", mesaj + 14);
      bip(120);
      pauza_ms(2400);
    } else if (incepe_cu(mesaj, "ALERTA INTRUS: ")) {
      uart_linie("    [!] INTRUS DETECTAT -> alarma 3 s!");
      lcd_eveniment("ACCES RESPINS!", mesaj + 15);
      sirena();
    } else {
      uart_linie("    [?] Mesaj necunoscut, ignorat.");
      continue;
    }
    lcd_doua_linii("Nod 1 Conectat!", "Astept carduri..");
  }
}
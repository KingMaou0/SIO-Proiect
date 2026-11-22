/*
 * NOD 1 - Arduino Nano - Terminal acces la usa
 * RFID RC522 + Servo SG90 + LED verde/rosu + Buzzer + nRF24L01+ (TX cu ACK software)
 *
 *
 * Pini:
 *   PD2 = D2  LED verde      PB0 = D8   CSN nRF24
 *   PD3 = D3  servo          PB1 = D9   RST RC522
 *   PD4 = D4  LED rosu       PB2 = D10  SDA(SS) RC522
 *   PD5 = D5  buzzer         PB3 = D11  MOSI
 *   PD7 = D7  CE nRF24       PB4 = D12  MISO
 *                            PB5 = D13  SCK
 *   UART 9600 baud pentru Serial Monitor
 *
 * Protocol radio:
 *   - pachet de 32 octeti: text terminat cu 0 + octetul 31 = numar de secventa
 *   - Nod 2 trimite inapoi exact acelasi pachet (ecou) = ACK
 *   - daca nu vine ecoul in 150 ms, retrimitem, maxim 10 incercari
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdint.h>

// pini
#define LED_V    PD2
#define SERVO    PD3
#define LED_R    PD4
#define BUZ      PD5
#define NRF_CE   PD7

#define NRF_CSN  PB0
#define RC_RST   PB1
#define RC_SS    PB2

// setari
#define SERVO_INCHIS   1088   // 0.5us/tick -> 544 us  (~0 grade)
#define SERVO_DESCHIS  2944   // 0.5us/tick -> 1472 us (~90 grade)

#define MAX_INCERCARI  10
#define TIMEOUT_ACK_MS 150

const uint8_t ADRESA_RF[5] = {'0', '0', '0', '0', '1'};
const uint8_t UID_BUN[4]   = {0x76, 0x4B, 0x2E, 0x03};   // cardul alb
const char HANDSHAKE[]     = "Alex te bat cu LCD-ul paralel!";

uint8_t secventa = 0;   // creste la fiecare mesaj, Nod 2 il foloseste ca sa nu ia dubluri

// intarzieri 
// _delay_ms vrea constanta, asa ca facem bucla de 1 ms
void pauza_ms(uint16_t ms) {
  while (ms--) _delay_ms(1);
}
void pauza_us(uint16_t us) {
  while (us--) _delay_us(1);
}

// UART (doar TX)
void uart_init() {
  UBRR0 = 103;                                // 16MHz / (16 * 9600) - 1
  UCSR0B = (1 << TXEN0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);     // 8N1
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
void uart_hex(uint8_t v) {
  const char hx[] = "0123456789ABCDEF";
  uart_char(hx[v >> 4]);
  uart_char(hx[v & 0x0F]);
}
void uart_numar(uint8_t v) {
  if (v >= 100) uart_char('0' + v / 100);
  if (v >= 10)  uart_char('0' + (v / 10) % 10);
  uart_char('0' + v % 10);
}

// SPI master
void spi_init() {
  DDRB |= (1 << NRF_CSN) | (1 << RC_RST) | (1 << RC_SS) | (1 << PB3) | (1 << PB5);
  DDRB &= ~(1 << PB4);                           // MISO intrare
  PORTB |= (1 << NRF_CSN) | (1 << RC_SS);       // ambele slave-uri dezactivate
  SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR0); // master, mod 0, f/16 = 1 MHz
}
uint8_t spi(uint8_t b) {
  SPDR = b;
  while (!(SPSR & (1 << SPIF)));
  return SPDR;
}

// servo cu Timer1
// D3 nu e pin OC1A/OC1B, deci facem PWM din intreruperi:
// COMPA (la 20 ms) -> pin HIGH, COMPB (dupa latimea impulsului) -> pin LOW
volatile uint16_t servo_poz = SERVO_INCHIS;

ISR(TIMER1_COMPA_vect) {
  OCR1B = servo_poz;
  PORTD |= (1 << SERVO);
}
ISR(TIMER1_COMPB_vect) {
  PORTD &= ~(1 << SERVO);
}

void servo_init() {
  DDRD |= (1 << SERVO);
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11);   // CTC cu top in OCR1A, prescaler 8 -> 0.5 us
  OCR1A = 39999;                         // 40000 * 0.5 us = 20 ms
  OCR1B = SERVO_INCHIS;
  TIMSK1 = (1 << OCIE1A) | (1 << OCIE1B);
}
void servo_pune(uint16_t poz) {
  cli();               // variabila de 16 biti, o scriem cu intreruperile oprite
  servo_poz = poz;
  sei();
}

// LED / buzzer
void led_verde(uint8_t on) { if (on) PORTD |= (1 << LED_V); else PORTD &= ~(1 << LED_V); }
void led_rosu(uint8_t on)  { if (on) PORTD |= (1 << LED_R); else PORTD &= ~(1 << LED_R); }
void bip(uint16_t ms) {
  PORTD |= (1 << BUZ);
  pauza_ms(ms);
  PORTD &= ~(1 << BUZ);
}

// RFID MFRC522
#define CommandReg     0x01
#define ComIrqReg      0x04
#define DivIrqReg      0x05
#define ErrorReg       0x06
#define FIFODataReg    0x09
#define FIFOLevelReg   0x0A
#define BitFramingReg  0x0D
#define CollReg        0x0E
#define ModeReg        0x11
#define TxControlReg   0x14
#define TxASKReg       0x15
#define CRCResultRegH  0x21
#define CRCResultRegL  0x22
#define TModeReg       0x2A
#define TPrescalerReg  0x2B
#define TReloadRegH    0x2C
#define TReloadRegL    0x2D

#define CMD_IDLE        0x00
#define CMD_CALC_CRC    0x03
#define CMD_TRANSCEIVE  0x0C
#define CMD_SOFT_RESET  0x0F

// adresa pe SPI la RC522: bit7 = citire, bitii 6..1 = registrul, bit0 = 0
void rc_scrie(uint8_t reg, uint8_t val) {
  PORTB &= ~(1 << RC_SS);
  spi((reg << 1) & 0x7E);
  spi(val);
  PORTB |= (1 << RC_SS);
}
uint8_t rc_citeste(uint8_t reg) {
  PORTB &= ~(1 << RC_SS);
  spi(((reg << 1) & 0x7E) | 0x80);
  uint8_t v = spi(0);
  PORTB |= (1 << RC_SS);
  return v;
}

void rc_init() {
  PORTB &= ~(1 << RC_RST);       // reset hardware
  pauza_us(10);
  PORTB |= (1 << RC_RST);
  pauza_ms(50);

  rc_scrie(CommandReg, CMD_SOFT_RESET);
  pauza_ms(50);

  rc_scrie(TModeReg, 0x80);       // timer intern porneste automat dupa TX
  rc_scrie(TPrescalerReg, 0xA9);  // ~25 us pe tick
  rc_scrie(TReloadRegH, 0x03);    // 1000 tick-uri = ~25 ms timeout
  rc_scrie(TReloadRegL, 0xE8);
  rc_scrie(TxASKReg, 0x40);       // modulatie 100% ASK
  rc_scrie(ModeReg, 0x3D);        // CRC preset 0x6363 (ISO 14443A)
  rc_scrie(TxControlReg, rc_citeste(TxControlReg) | 0x03);  // antena pornita
}

// trimite 'n_tx' octeti la card si citeste raspunsul in 'rx'
// biti_ultim = cati biti din ultimul octet se trimit (7 pt REQA, 0 = tot octetul)
// intoarce numarul de octeti primiti, sau -1 la eroare
int8_t rc_transceive(const uint8_t *tx, uint8_t n_tx, uint8_t *rx, uint8_t max_rx, uint8_t biti_ultim) {
  rc_scrie(CommandReg, CMD_IDLE);
  rc_scrie(ComIrqReg, 0x7F);        // sterge flag-urile de intrerupere
  rc_scrie(FIFOLevelReg, 0x80);     // goleste FIFO
  for (uint8_t i = 0; i < n_tx; i++) rc_scrie(FIFODataReg, tx[i]);

  rc_scrie(BitFramingReg, biti_ultim);
  rc_scrie(CommandReg, CMD_TRANSCEIVE);
  rc_scrie(BitFramingReg, biti_ultim | 0x80);   // StartSend

  uint16_t asteptare = 2000;
  while (1) {
    uint8_t irq = rc_citeste(ComIrqReg);
    if (irq & 0x30) break;                // RxIRq sau IdleIRq -> gata
    if (irq & 0x01) return -1;            // TimerIRq -> niciun card
    if (--asteptare == 0) return -1;
  }
  rc_scrie(BitFramingReg, 0x00);

  if (rc_citeste(ErrorReg) & 0x13) return -1;   // BufferOvfl / Parity / Protocol

  uint8_t n = rc_citeste(FIFOLevelReg);
  if (n > max_rx) return -1;
  for (uint8_t i = 0; i < n; i++) rx[i] = rc_citeste(FIFODataReg);
  return n;
}

void rc_crc(const uint8_t *date, uint8_t n, uint8_t *rezultat) {
  rc_scrie(CommandReg, CMD_IDLE);
  rc_scrie(DivIrqReg, 0x04);
  rc_scrie(FIFOLevelReg, 0x80);
  for (uint8_t i = 0; i < n; i++) rc_scrie(FIFODataReg, date[i]);
  rc_scrie(CommandReg, CMD_CALC_CRC);

  uint16_t t = 5000;
  while (!(rc_citeste(DivIrqReg) & 0x04) && --t);   // CRCIRq
  rc_scrie(CommandReg, CMD_IDLE);

  rezultat[0] = rc_citeste(CRCResultRegL);
  rezultat[1] = rc_citeste(CRCResultRegH);
}

// REQA -> ANTICOLLISION -> SELECT. Intoarce 1 daca a citit un UID de 4 octeti
uint8_t rc_citeste_uid(uint8_t *uid) {
  uint8_t rx[5];

  rc_scrie(CollReg, rc_citeste(CollReg) & ~0x80);

  uint8_t reqa = 0x26;
  if (rc_transceive(&reqa, 1, rx, 2, 7) != 2) return 0;          // ATQA = 2 octeti

  uint8_t anticol[2] = {0x93, 0x20};
  if (rc_transceive(anticol, 2, rx, 5, 0) != 5) return 0;        // 4 UID + BCC
  if ((rx[0] ^ rx[1] ^ rx[2] ^ rx[3]) != rx[4]) return 0;        // verificare BCC

  uint8_t sel[9] = {0x93, 0x70, rx[0], rx[1], rx[2], rx[3], rx[4], 0, 0};
  rc_crc(sel, 7, &sel[7]);
  uint8_t sak[3];
  rc_transceive(sel, 9, sak, 3, 0);     // SELECT, ca sa putem trimite HALT dupa

  for (uint8_t i = 0; i < 4; i++) uid[i] = rx[i];
  return 1;
}

// HALT - cardul nu mai raspunde pana nu e luat si pus la loc
void rc_halt() {
  uint8_t h[4] = {0x50, 0x00, 0, 0};
  rc_crc(h, 2, &h[2]);
  uint8_t gunoi[2];
  rc_transceive(h, 4, gunoi, 2, 0);     // la HALT cardul nu raspunde, e normal
  rc_scrie(CommandReg, CMD_IDLE);
}

uint8_t card_valid(const uint8_t *uid) {
  for (uint8_t i = 0; i < 4; i++)
    if (uid[i] != UID_BUN[i]) return 0;
  return 1;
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

#define CFG_TX  0x0E   // PWR_UP + CRC 2 octeti, PRIM_RX = 0
#define CFG_RX  0x0F   // la fel, PRIM_RX = 1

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

void nrf_init() {
  DDRD |= (1 << NRF_CE);
  ce(0);
  pauza_ms(100);                     // modulul are nevoie de ~100 ms dupa alimentare

  nrf_scrie(NRF_CONFIG, 0x00);       // power down cat il configuram
  pauza_ms(5);
  nrf_scrie(NRF_EN_AA, 0x00);        // fara auto-ACK hardware
  nrf_scrie(NRF_EN_RXADDR, 0x01);    // doar pipe 0
  nrf_scrie(NRF_SETUP_AW, 0x03);     // adrese de 5 octeti
  nrf_scrie(NRF_SETUP_RETR, 0x00);   // fara retrimiteri hardware
  nrf_scrie(NRF_RF_CH, 76);          // 2476 MHz
  nrf_scrie(NRF_RF_SETUP, 0x26);     // 250 kbps, 0 dBm
  nrf_scrie_buf(NRF_TX_ADDR, ADRESA_RF, 5);
  nrf_scrie_buf(NRF_RX_ADDR_P0, ADRESA_RF, 5);
  nrf_scrie(NRF_RX_PW_P0, 32);       // payload fix de 32 octeti
  nrf_comanda(CMD_FLUSH_TX);
  nrf_comanda(CMD_FLUSH_RX);
  nrf_scrie(NRF_STATUS, 0x70);       // sterge RX_DR, TX_DS, MAX_RT
  nrf_scrie(NRF_CONFIG, CFG_TX);
  pauza_ms(5);                       // pornire oscilator (1.5 ms minim)
}

// trimite un pachet de 32 octeti o singura data
void nrf_trimite(const uint8_t *pachet) {
  ce(0);
  nrf_scrie(NRF_CONFIG, CFG_TX);
  pauza_us(150);
  nrf_comanda(CMD_FLUSH_TX);
  nrf_scrie(NRF_STATUS, 0x70);

  PORTB &= ~(1 << NRF_CSN);
  spi(CMD_W_TX_PAYLOAD);
  for (uint8_t i = 0; i < 32; i++) spi(pachet[i]);
  PORTB |= (1 << NRF_CSN);

  ce(1);                             // puls de minim 10 us porneste emisia
  pauza_us(20);
  ce(0);

  for (uint16_t t = 0; t < 1000; t++) {          // ~1.5 ms la 250 kbps, asteptam max ~10 ms
    if (nrf_comanda(CMD_NOP) & 0x20) break;      // TX_DS
    pauza_us(10);
  }
  nrf_scrie(NRF_STATUS, 0x70);
}

// trece pe receptie si asteapta ecoul. 1 = a venit exact pachetul nostru inapoi
uint8_t nrf_asteapta_ecou(const uint8_t *pachet) {
  nrf_comanda(CMD_FLUSH_RX);
  nrf_scrie(NRF_CONFIG, CFG_RX);
  ce(1);

  uint8_t ok = 0;
  for (uint16_t t = 0; t < TIMEOUT_ACK_MS * 10 && !ok; t++) {   // pasi de ~100 us
    if (!(nrf_citeste(NRF_FIFO_STATUS) & 0x01)) {               // RX_EMPTY = 0 -> avem ceva
      uint8_t primit[32];
      PORTB &= ~(1 << NRF_CSN);
      spi(CMD_R_RX_PAYLOAD);
      for (uint8_t i = 0; i < 32; i++) primit[i] = spi(CMD_NOP);
      PORTB |= (1 << NRF_CSN);
      nrf_scrie(NRF_STATUS, 0x40);                              // sterge RX_DR

      ok = 1;
      for (uint8_t i = 0; i < 32; i++)
        if (primit[i] != pachet[i]) ok = 0;
    }
    pauza_us(100);
  }

  ce(0);
  nrf_scrie(NRF_CONFIG, CFG_TX);
  return ok;
}

// pune textul in pachet + numarul de secventa pe ultimul octet
void fa_pachet(uint8_t *pachet, const char *text, uint8_t secv) {
  for (uint8_t i = 0; i < 32; i++) pachet[i] = 0;
  for (uint8_t i = 0; i < 31 && text[i]; i++) pachet[i] = text[i];
  pachet[31] = secv;
}

// trimite pana vine ACK. max_incercari = 0 -> incearca la infinit (pt handshake)
// intoarce numarul de incercari, sau 0 daca n-a mers
uint8_t trimite_cu_ack(const char *text, uint8_t secv, uint8_t max_incercari) {
  uint8_t pachet[32];
  fa_pachet(pachet, text, secv);

  uint8_t incercari = 0;
  while (1) {
    incercari++;
    nrf_trimite(pachet);
    if (nrf_asteapta_ecou(pachet)) return incercari;
    if (max_incercari && incercari >= max_incercari) return 0;
    if (incercari == 255) incercari = 1;     // sa nu dea pe dinafara la handshake
    pauza_ms(40);
  }
}

// program principal
// folosim main() in loc de setup()/loop() -> nu mai porneste nimic din Arduino
// (Timer0 pt millis etc.), avem tot microcontrolerul pentru noi
int main(void) {
  DDRD |= (1 << LED_V) | (1 << LED_R) | (1 << BUZ);
  PORTD &= ~((1 << LED_V) | (1 << LED_R) | (1 << BUZ));

  uart_init();
  spi_init();
  servo_init();
  sei();
  pauza_ms(400);

  uart_linie("");
  uart_linie("=== NOD 1: SISTEM CONTROL ACCES ===");

  led_verde(1); led_rosu(1);          // test LED-uri + buzzer
  bip(100); pauza_ms(100); bip(100);
  led_verde(0); led_rosu(0);

  rc_init();
  nrf_init();

  if (nrf_citeste(NRF_CONFIG) == CFG_TX) uart_linie("[OK] SPI si radio gata.");
  else                                   uart_linie("[EROARE] Radioul nu raspunde, verifica firele SPI!");

  uart_linie("[...] Astept Nod 2...");
  trimite_cu_ack(HANDSHAKE, 0, 0);     // secventa 0 = handshake, incearca la infinit
  uart_linie("[CONECTAT] Legatura radio cu Nod 2 confirmata!");
  uart_linie("");

  led_verde(1); bip(80); pauza_ms(150); led_verde(0);

  while (1) {
    uint8_t uid[4];
    if (!rc_citeste_uid(uid)) {
      pauza_ms(50);
      continue;
    }

    uint8_t ok = card_valid(uid);

    // mesajul: "ACCES PERMIS: 764B2E03" sau "ALERTA INTRUS: 764B2E03"
    const char *inceput = ok ? "ACCES PERMIS: " : "ALERTA INTRUS: ";
    const char hx[] = "0123456789ABCDEF";
    char mesaj[32];
    uint8_t k = 0;
    while (inceput[k]) { mesaj[k] = inceput[k]; k++; }
    for (uint8_t i = 0; i < 4; i++) {
      mesaj[k++] = hx[uid[i] >> 4];
      mesaj[k++] = hx[uid[i] & 0x0F];
    }
    mesaj[k] = 0;

    uart_text("Card detectat UID: ");
    for (uint8_t i = 0; i < 4; i++) {
      uart_hex(uid[i]);
      if (i < 3) uart_char(' ');
    }
    uart_linie("");

    secventa++;
    if (secventa == 0) secventa = 1;   // 0 e rezervat pt handshake

    if (ok) {
      uart_linie(" -> [SAFE] Acces permis, deschid usa...");
      led_rosu(0); led_verde(1);
      bip(120);
      servo_pune(SERVO_DESCHIS);
    } else {
      uart_linie(" -> [INTRUS] Card neautorizat, trimit alerta...");
      led_verde(0); led_rosu(1);
      bip(100); pauza_ms(80); bip(100); pauza_ms(80); bip(100);
    }

    uint8_t n = trimite_cu_ack(mesaj, secventa, MAX_INCERCARI);
    if (n) {
      uart_text("    [ACK] Nod 2 a confirmat dupa ");
      uart_numar(n);
      uart_linie(" incercari.");
    } else {
      uart_linie("    [EROARE] Nod 2 nu raspunde, mesaj pierdut!");
    }

    if (ok) {
      pauza_ms(2500);
      servo_pune(SERVO_INCHIS);
      led_verde(0);
    } else {
      pauza_ms(1500);
      led_rosu(0);
    }

    rc_halt();
    pauza_ms(300);
  }
}
#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/eeprom.h>
#include <stdint.h>

// ============================================================
//  CONTROLE REMOTO UNIVERSAL - ATmega328P @ 16 MHz
//  Perfil 0: Projetor EPSON  (NECext, endereço 0x83 0x55)
//  Perfil 1: TV LG           (NEC,    endereço 0x04)
//  Troca de perfil: botão MODE em PC5 (pressionar = GND)
// ============================================================

//Definindo constantes para configuração dos LEDs
#define LEDS_DDR DDRD
#define LEDS_PORT PORTD
#define IR_LED_PIN PD3 //LED infravermelho (active-HIGH)
//LEDs de indicação de perfil (active-LOW)
#define EPSON_LED_PIN PD0
#define OTHER_LED_PIN PD1
#define LED_ON(pin)     (LEDS_PORT &= ~(1 << (pin)))
#define LED_OFF(pin)    (LEDS_PORT |=  (1 << (pin)))

// Botão MODE (troca de perfil): PC5, com pull-up externo de 10k no esquema
#define MODE_BTN_PIN PC5

//Máscaras dos botões
// PB0..PB2 -> botão 1..3 (comandos)
// PC0..PC4 -> botão 4..8 (comandos)
// PC5      -> MODE (troca de perfil, não envia código IR)
#define BTN_PORTB_MASK  0x07
#define BTN_PORTC_MASK  0x3F // todos os pinos usados em PC (inclui MODE)
#define CMD_PORTC_MASK  0x1F // só PC0..PC4 são botões de comando

//Constantes (em microsegundos) do protocolo NEC
#define NEC_HDR_MARK    9000
#define NEC_HDR_SPACE   4500
#define NEC_BIT_MARK    562
#define NEC_ONE_SPACE   1687
#define NEC_ZERO_SPACE  562

// ------------------------------------------------------------
//  PERFIS
// ------------------------------------------------------------
#define PROFILE_EPSON 0
#define PROFILE_TV    1
#define NUM_BUTTONS   8 // botões de comando (MODE não conta)

// NOVO: o perfil fica salvo na EEPROM para sobreviver à troca de pilha
static uint8_t EEMEM ee_profile = PROFILE_EPSON;
static uint8_t current_profile = PROFILE_EPSON;

// ------------------------------------------------------------
//  Os códigos abaixo estão no formato que send_nec_frame() espera:
//  os 4 bytes (endereço, endereço', comando, comando') já com os bits
//  de cada byte invertidos (LSB-first), e enviados do MSB do uint32.
//  Mesmo formato que a IRDB/IRremote mostram (ex.: 0xC1AA09F6, 0x20DF10EF).
// ------------------------------------------------------------

// CORRIGIDO: o código do botão 3 (PB2) estava comentado, mas o botão existe
// e read_buttons() retorna 2 para ele. Resultado: todos os botões depois dele
// enviavam o código do vizinho. Agora a tabela tem 1 entrada por botão de
// comando (índices 0..7), na mesma ordem de read_buttons().
const uint32_t EPSON_CODES[NUM_BUTTONS] = {
    0xC1AA09F6UL, // 0: botão 1 (PB0) - Power
    0xC1AA29D6UL, // 1: botão 2 (PB1) - Source
    0xC1AA31CEUL, // 2: botão 3 (PB2) - Source Search (antes comentado)
    0xC1AA59A6UL, // 3: botão 4 (PC0) - Menu
    0xC1AA21DEUL, // 4: botão 5 (PC1) - Esc
    0xC1AA0DF2UL, // 5: botão 6 (PC2) - Up
    0xC1AA4DB2UL, // 6: botão 7 (PC3) - Down
    0xC1AA8D72UL  // 7: botão 8 (PC4) - Enter
};
// (o antigo 0xC1AA11EE, que ficava no último botão, saiu: PC5 agora é MODE)

// NOVO: TV LG (protocolo NEC padrão, endereço 0x04 -> 0x20DF)
const uint32_t TV_CODES[NUM_BUTTONS] = {
    0x20DF10EFUL, // 0: botão 1 (PB0) - Power      (cmd 0x08)
    0x20DFD02FUL, // 1: botão 2 (PB1) - Input      (cmd 0x0B)
    0x20DF906FUL, // 2: botão 3 (PB2) - Mute       (cmd 0x09)
    0x20DF40BFUL, // 3: botão 4 (PC0) - Vol+       (cmd 0x02)
    0x20DFC03FUL, // 4: botão 5 (PC1) - Vol-       (cmd 0x03)
    0x20DF00FFUL, // 5: botão 6 (PC2) - Canal+     (cmd 0x00)
    0x20DF807FUL, // 6: botão 7 (PC3) - Canal-     (cmd 0x01)
    0x20DFC23DUL  // 7: botão 8 (PC4) - Menu       (cmd 0x43)
};

void gpio_init(void) {
    // PD1 em HIGH antes de virar saída para o LED (active-LOW) não piscar
    LEDS_PORT |= 0x02;
    LEDS_DDR  |= 0x03;

    // PB0..PB2 entradas COM pull-up interno (botão pressionado = 0)
    // ALTERADO: antes o pull-up estava desligado. Sem resistor externo, a
    // entrada flutua e dispara teclas falsas. Com resistor externo também
    // funciona (ficam em paralelo).
    DDRB  &= ~BTN_PORTB_MASK;
    PORTB |=  BTN_PORTB_MASK;

    // PC0..PC5 entradas com pull-up (PC5 = MODE)
    DDRC  &= ~BTN_PORTC_MASK;
    PORTC |=  BTN_PORTC_MASK;
}

//Timer 2: portadora de 38 kHz em PD3 (OC2B)
void timer2_carrier_init(void) {
    LEDS_DDR  |= (1 << IR_LED_PIN);
    LEDS_PORT &= ~(1 << IR_LED_PIN);

    TCCR2A = 0;
    TCCR2B = 0;
    TCNT2  = 0;

    // 16 MHz / (2 * 1 * (1 + 209)) = 38.095 kHz
    OCR2A  = 209;
    TCCR2A = (1 << WGM21);  // CTC
    TCCR2B = (1 << CS20);   // sem prescaler
}

void timer1_delay_init(void) {
    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1  = 0;
    // CTC, prescaler 8 (0.5 us por tick)
    TCCR1B = (1 << WGM12) | (1 << CS11);
}

void delay_us_timer1(uint16_t us) {
    // CORRIGIDO: com us == 0, (us*2)-1 virava 65535 e travava ~32 ms.
    // O send_nec_frame() chama ir_space(0) no fim do quadro.
    if (us == 0) return;

    TCNT1 = 0;
    TIFR1 = (1 << OCF1A); // CORRIGIDO: escrita direta limpa só esse flag
    OCR1A = (us * 2) - 1;

    while (!(TIFR1 & (1 << OCF1A))) { }
}

void delay_ms_timer1(uint16_t ms) {
    while (ms--) {
        delay_us_timer1(1000);
    }
}

static inline void ir_mark(uint16_t us) {
    TCNT2 = 0;
    TCCR2A |= (1 << COM2B0);          // conecta OC2B (PD3) -> 38 kHz
    delay_us_timer1(us);
    TCCR2A &= ~(1 << COM2B0);         // desconecta
    LEDS_PORT &= ~(1 << IR_LED_PIN);  // PD3 em 0
}

static inline void ir_space(uint16_t us) {
    TCCR2A &= ~(1 << COM2B0);
    LEDS_PORT &= ~(1 << IR_LED_PIN);
    delay_us_timer1(us);
}

// Os dois perfis usam o mesmo protocolo NEC (mesmas temporizações),
// então uma única função de envio atende os dois.
void send_nec_frame(uint32_t data) {
    ir_mark(NEC_HDR_MARK);
    ir_space(NEC_HDR_SPACE);

    for (uint8_t i = 0; i < 32; i++) {
        ir_mark(NEC_BIT_MARK);
        if (data & 0x80000000UL) {
            ir_space(NEC_ONE_SPACE);
        } else {
            ir_space(NEC_ZERO_SPACE);
        }
        data <<= 1;
    }

    ir_mark(NEC_BIT_MARK); // stop bit
    ir_space(0);
}

/**
 * Retorna 0..7 se algum botão de comando estiver pressionado, ou -1.
 * 0..2 -> botão 1..3 (PB0..PB2)
 * 3..7 -> botão 4..8 (PC0..PC4)
 * PC5 (MODE) NÃO é lido aqui.
 */
int8_t read_buttons(void) {
    uint8_t b_state = (~PINB) & BTN_PORTB_MASK;
    uint8_t c_state = (~PINC) & CMD_PORTC_MASK;

    if (b_state) {
        for (uint8_t i = 0; i < 3; i++) {
            if (b_state & (1 << i)) return i;
        }
    }
    if (c_state) {
        for (uint8_t i = 0; i < 5; i++) {
            if (c_state & (1 << i)) return i + 3;
        }
    }
    return -1;
}

// ------------------------------------------------------------
//  NOVO: lógica de perfis
// ------------------------------------------------------------

// Acende o LED do perfil ativo e apaga o outro (LEDs são active-LOW)
void update_profile_leds(void) {
    if (current_profile == PROFILE_EPSON) {
        LED_ON(EPSON_LED_PIN);
        LED_OFF(OTHER_LED_PIN);
    } else {
        LED_OFF(EPSON_LED_PIN);
        LED_ON(OTHER_LED_PIN);
    }
}

// Lê o perfil salvo. EEPROM virgem vale 0xFF -> cai no perfil EPSON.
void profile_load(void) {
    uint8_t p = eeprom_read_byte(&ee_profile);
    current_profile = (p == PROFILE_TV) ? PROFILE_TV : PROFILE_EPSON;
}

// eeprom_update_byte só grava se o valor mudou (poupa ciclos de escrita)
void profile_save(void) {
    eeprom_update_byte(&ee_profile, current_profile);
}

// Botão MODE pressionado? (active-LOW)
static inline uint8_t profile_btn_pressed(void) {
    return !(PINC & (1 << MODE_BTN_PIN));
}

// Escolhe a tabela de códigos do perfil ativo
static inline uint32_t get_code(uint8_t btn) {
    return (current_profile == PROFILE_TV) ? TV_CODES[btn] : EPSON_CODES[btn];
}

int main(void) {
    gpio_init();
    timer2_carrier_init();
    timer1_delay_init();

    profile_load();
    update_profile_leds();

    while (1) {
        // --- 1) Troca de perfil ---
        if (profile_btn_pressed()) {
            delay_ms_timer1(20); // debounce
            if (profile_btn_pressed()) {
                current_profile ^= 1; // 0 <-> 1
                update_profile_leds();
                profile_save();
                while (profile_btn_pressed()) {
                    delay_ms_timer1(10); // espera soltar
                }
                delay_ms_timer1(20);
            }
        }

        // --- 2) Botões de comando ---
        int8_t btn = read_buttons();

        if (btn >= 0) {
            delay_ms_timer1(20); // debounce

            if (read_buttons() == btn) {
                send_nec_frame(get_code((uint8_t)btn));

                delay_ms_timer1(50);

                while (read_buttons() != -1) {
                    delay_ms_timer1(10);
                }
            }
        }
    }

    return 0;
}
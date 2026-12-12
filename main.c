#define F_CPU 16000000UL
#include <avr/io.h>
#include <stdint.h>

// ============================================================
//  CONTROLE REMOTO UNIVERSAL - ATmega328P @ 16 MHz
//  Perfil 0: Projetor EPSON  (NECext, endereco 0x83 0x55)
//  Perfil 1: TV LG           (NEC,    endereco 0x04)
//  Troca de perfil: botao MODE em PC5 
// ============================================================

//Definindo constantes para configuracao dos LEDs
#define LEDS_DDR DDRD //Registrador de direção do pino 1 output 0 input
#define LEDS_PORT PORTD //Registrador da porta D
#define IR_LED_PIN PD3 //Seleciona o bit 3 do portD, essencialmente 0x03 para o led infravermelho (active-HIGH)
//LEDs de indicacao de perfil (active-LOW)
#define EPSON_LED_PIN PD0 //LED vermelho (perfil EPSON)
#define OTHER_LED_PIN PD1 //LED Amarelo (perfil TV LG)
// Placa configurada de forma que 0 liga os leds (active low) (Sink current when pin = 0)
#define LED_ON(pin)     (LEDS_PORT &= ~(1 << (pin)))
#define LED_OFF(pin)    (LEDS_PORT |=  (1 << (pin)))

// Botao MODE (troca de perfil): PC5, com pull-up externo de 10k no esquema
#define MODE_BTN_PIN PC5

//Mascaras dos botoes
// PB0..PB2 -> botao 1..3 (comandos)
// PC0..PC4 -> botao 4..8 (comandos)
// PC5      -> MODE (troca de perfil, nao envia codigo IR)
#define BTN_PORTB_MASK  0x07 // 0b00000111 (PB0..PB2)
#define BTN_PORTC_MASK  0x3F // 0b00111111 (PC0..PC5)
//Constantes (em microsegundos) do do protocolo infravermelho NEC
#define NEC_HDR_MARK    9000 //Burst inicial para acordar o dispositivo
#define NEC_HDR_SPACE   4500 //Lacuna silenciosa após o burst inicial para sinalizar que um quadro padrão de 32-bit vai começar
#define NEC_BIT_MARK    562 //O burst de 38KHz padrão enviado no início de cada bit de dados e no final como stop bit
#define NEC_ONE_SPACE   1687 //Uma longa lacuna silenciosa após NEC_BIT_MARK representa 1 binário 
#define NEC_ZERO_SPACE  562 //Uma lacuna curta silenciosa após NEC_BIT_MARK representa 0 binário


// ------------------------------------------------------------
//  PERFIS
// ------------------------------------------------------------
#define EE_PROFILE_ADDR 0x00 // endereco na EEPROM onde o perfil ativo é salvo
#define PROFILE_EPSON 0
#define PROFILE_TV    1
#define NUM_BUTTONS   8 // botoes de comando (MODE nao conta)

// NOVO: o perfil fica salvo na EEPROM para sobreviver a troca de pilha
static uint8_t current_profile = PROFILE_EPSON;

// ------------------------------------------------------------
//  Os codigos abaixo estao no formato que send_nec_frame() espera:
//  os 4 bytes (endereco, endereco', comando, comando') ja com os bits
//  de cada byte invertidos (LSB-first), e enviados do MSB do uint32.
//  Mesmo formato que a IRDB/IRremote mostram (ex.: 0xC1AA09F6, 0x20DF10EF).
// ------------------------------------------------------------

//Codigo NEC do projetor EPSON
const uint32_t EPSON_CODES[NUM_BUTTONS] = {
    0xC1AA09F6UL, // 0: botao 1 (PB0) - Power
    0xC1AA29D6UL, // 1: botao 2 (PB1) - Source
    0xC1AA11EEUL, // 2: botao 3 (PB2) - Freeze / Mute / Vol+
    0xC1AA59A6UL, // 3: botao 4 (PC0) - Menu
    0xC1AA21DEUL, // 4: botao 5 (PC1) - Esc
    0xC1AA0DF2UL, // 5: botao 6 (PC2) - Up
    0xC1AA4DB2UL, // 6: botao 7 (PC3) - Down
    0xC1AA8D72UL  // 7: botao 8 (PC4) - Enter
};

// Codigo NEC das TVs LG
const uint32_t TV_CODES[NUM_BUTTONS] = {
    0x20DF10EFUL, // 0: botao 1 (PB0) - Power      (cmd 0x08)
    0x20DFD02FUL, // 1: botao 2 (PB1) - Input      (cmd 0x0B)
    0x20DF906FUL, // 2: botao 3 (PB2) - Mute       (cmd 0x09)
    0x20DF40BFUL, // 3: botao 4 (PC0) - Vol+       (cmd 0x02)
    0x20DFC03FUL, // 4: botao 5 (PC1) - Vol-       (cmd 0x03)
    0x20DF00FFUL, // 5: botao 6 (PC2) - Canal+     (cmd 0x00)
    0x20DF807FUL, // 6: botao 7 (PC3) - Canal-     (cmd 0x01)
    0x20DFC23DUL  // 7: botao 8 (PC4) - Menu       (cmd 0x43)
};

void gpio_init(void) {
    // 1. Pre-load PD1 HIGH antes de ativar as saídas para que o LED em PD1 por ser active-LOW continue apagado indicando que está no perfil 0 por padrão 
    LEDS_PORT |= 0x02; //0b00000010
    LEDS_DDR  |= 0x03; //0b00000011

    // 2. Configurando PB0..PB2 como entradas
    DDRB  &= ~BTN_PORTB_MASK;
    PORTB &= ~BTN_PORTB_MASK; // pull-up externo de 10k no esquema, entao nao habilitar pull-up interno

    // 3. Configurando PC0..PC5 como entradas
    DDRC  &= ~BTN_PORTC_MASK;
    PORTC &= ~BTN_PORTC_MASK; // pull-up externo de 10k no esquema, entao nao habilitar pull-up interno
}

//Inicialização do timer 2 utilizado na portadora 38KHz
void timer2_carrier_init(void) {
    // Iniciando PD3 como output, inicialmente LOW
    LEDS_DDR  |= (1 << IR_LED_PIN); //Shifts 1 to the left 3 times 0b00001000
    LEDS_PORT &= ~(1 << IR_LED_PIN);

    // Timer Counter Control registers A e B escrever 0 para limpar qualquer configuração/ruído que pudesse estar lá
    TCCR2A = 0;
    TCCR2B = 0; //
    TCNT2  = 0; //Timer Counter Register 2 resetando o contador de 8bits para garantir que comece do 0

    // 16 MHz / (2 * 1 * (1 + 209)) = 38.095 kHz
    OCR2A  = 209; //Output compare register 2A registrador que mantém o valor limite até o qual o timer conta
    TCCR2A = (1 << WGM21); // Waveform generation mode bit 1 configura o Timer 2 para modo CTC (clear timer on compare match), faz ele resetar quando conta até 209
    TCCR2B = (1 << CS20);  // Conecta o Timer 2 diretamente ao clock de 16MHz do sistema sem prescaler
}

void timer1_delay_init(void) {
    //Mesma lógica do Timer 2
    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1  = 0;
    // CTC, prescaler 8 (0.5 us por tick)
    TCCR1B = (1 << WGM12) | (1 << CS11);
}

void delay_us_timer1(uint16_t us) {
    TCNT1 = 0;
    TIFR1 |= (1 << OCF1A); //Reset do interrupt 
    OCR1A = (us * 2) - 1; //Setando o Output compare register o menos 1 é devido ao fato de TCNT1 começar a contar a partir de 0 (ex: 20uS é 0 a 19)

    while (!(TIFR1 & (1 << OCF1A))) {
        //TCNT1 está sendo incrementado 1 a cada 0.5uS e enquanto TCNT1 < OCR1A TIFR1 & (1<<OCF1A) é 0
        //Quando TCNT1 == OCR1A o Timer1 seta OCF1A para 1 e reseta TCNT1 para 0 e o loop é encerrado
    }
}

void delay_ms_timer1(uint16_t ms) {
    while (ms--) {
        delay_us_timer1(1000);
    }
}

static inline void ir_mark(uint16_t us) {
    TCNT2 = 0;
    TCCR2A |= (1 << COM2B0); // Liga o sinal de comparação do Timer2 diretamente a PD3 fazendo ele ser chaveado a 38KHz
    delay_us_timer1(us); //Os delays do protocolo NEC
    TCCR2A &= ~(1 << COM2B0); //Desconecta o sinald e comparação do pino PD3 
    LEDS_PORT &= ~(1 << IR_LED_PIN); //Garante que PD3 fique em 0
}

static inline void ir_space(uint16_t us) {
    TCCR2A &= ~(1 << COM2B0); //Desconecta
    LEDS_PORT &= ~(1 << IR_LED_PIN); //Desliga LED
    delay_us_timer1(us); //Delay
}

void send_nec_frame(uint32_t data) {
    ir_mark(NEC_HDR_MARK);
    ir_space(NEC_HDR_SPACE);

    for (uint8_t i = 0; i < 32; i++) {
        ir_mark(NEC_BIT_MARK);
        if (data & 0x80000000UL) { //Máscara para o MSB
            ir_space(NEC_ONE_SPACE);
        } else {
            ir_space(NEC_ZERO_SPACE);
        }
        data <<= 1; //Os códigos vão sempre sofrendo shift para que a máscara sempre pega somente o MSB
    }

    ir_mark(NEC_BIT_MARK);//Stop bit
    ir_space(0);//Garantindo que o led fique apagado
}

/**
 * Retorna 0..7 se algum botao de comando estiver pressionado, ou -1.
 * 0..2 -> botao 1..3 (PB0..PB2)
 * 3..7 -> botao 4..8 (PC0..PC4)
 * PC5 (MODE) NAO e lido aqui.
 */
int8_t read_buttons(void) {
    uint8_t b_state = (~PINB) & BTN_PORTB_MASK;
    uint8_t c_state = (~PINC) & BTN_PORTC_MASK;

    if (b_state) {
        for (uint8_t i = 0; i < 3; i++) {
            if (b_state & (1 << i)) return i;
        }
    }
    if (c_state) {
        for (uint8_t i = 0; i < 6; i++) {
            if (c_state & (1 << i)) return i + 3;
        }
    }
    return -1;
}

// ------------------------------------------------------------
//  Logica de perfis
// ------------------------------------------------------------

// Acende o LED do perfil ativo e apaga o outro (LEDs sao active-LOW)
void update_profile_leds(void) {
    if (current_profile == PROFILE_EPSON) {
        LED_ON(EPSON_LED_PIN);
        LED_OFF(OTHER_LED_PIN);
    } else {
        LED_OFF(EPSON_LED_PIN);
        LED_ON(OTHER_LED_PIN);
    }
}

uint8_t eeprom_read_reg(uint16_t addr) {
    while (EECR & (1 << EEPE)); // espera a escrita anterior terminar
    EEAR = addr;
    EECR |= (1 << EERE); // inicia a leitura
    return EEDR;
}

void eeprom_update_reg(uint16_t addr, uint8_t data) {
    if (eeprom_read_reg(addr) == data) return; // nao precisa escrever

    while (EECR & (1 << EEPE));
    EEAR = addr;
    EEDR = data;

    EECR |= (1 << EEMPE); // habilita escrita
    EECR |= (1 << EEPE);  // inicia a escrita(limite de 4 ciclos)
}

// La o perfil salvo. EEPROM virgem vale 0xFF -> cai no perfil EPSON.
void profile_load(void) {
    uint8_t p = eeprom_read_reg(EE_PROFILE_ADDR);
    current_profile = (p == PROFILE_TV) ? PROFILE_TV : PROFILE_EPSON;
}

// eeprom_update_byte so grava se o valor mudou (poupa ciclos de escrita)
void profile_save(void) {
    eeprom_update_reg(EE_PROFILE_ADDR, current_profile);
}

// Botao MODE pressionado? (active-LOW)
static inline uint8_t profile_btn_pressed(void) {
    return !(PINC & (1 << MODE_BTN_PIN));
}

// Escolhe a tabela de codigos do perfil ativo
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
        // --- Botoes de comando ---
        int8_t btn = read_buttons();

        if (btn >= 0) {
            delay_ms_timer1(20); // debounce

            if (read_buttons() == btn) {
                if (btn < NUM_BUTTONS) { //Logica dos botoes de comando (1..8)
                    send_nec_frame(get_code((uint8_t)btn));
                } else { //Logica do botao MODE (troca de perfil)
                    current_profile ^= 1; // 0 <-> 1
                    update_profile_leds();
                    profile_save();
                }

                delay_ms_timer1(50);
                
                // Espera o botão ser solto para aceitar o próximo input
                while (read_buttons() != -1) {
                    delay_ms_timer1(10);
                }
            }
        }
    }

    return 0;
}
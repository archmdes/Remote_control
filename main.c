#define FREQ_CPU 16000000UL
#include <avr/io.h>
#include <stdint.h>

//Definindo constantes para configuração dos LEDs
#define LEDS_DDR DDRD //Registrador de direção do pino 1 output 0 input
#define LEDS_PORT PORTD //Registrador da porta D
#define IR_LED_PIN PD3 //Seleciona o bit 3 do portD, essencialmente 0x03 para o led infravermelho (active-HIGH)
//LEDs de indicação de perfil
#define EPSON_LED_PIN PD0
#define OTHER_LED_PIN PD1
// Placa configurada de forma que 0 liga os leds (active low) (Sink current when pin = 0)
#define LED_ON(pin)     (LEDS_PORT &= ~(1 << (pin)))
#define LED_OFF(pin)    (LEDS_PORT |=  (1 << (pin)))
//Máscaras dos botões
// PB0..PB2 -> Button1..Button3 (3 botões)
// PC0..PC5 -> Button4..Button9 (6 botões)
#define BTN_PORTB_MASK  0x07 // 0b00000111 (PB0..PB2)
#define BTN_PORTC_MASK  0x3F // 0b00111111 (PC0..PC5)
//Constantes (em microsegundos) do do protocolo infravermelho NEC
#define NEC_HDR_MARK    9000 //Burst inicial para acordar o dispositivo
#define NEC_HDR_SPACE   4500 //Lacuna silenciosa após o burst inicial para sinalizar que um quadro padrão de 32-bit vai começar
#define NEC_BIT_MARK    562 //O burst de 38KHz padrão enviado no início de cada bit de dados e no final como stop bit
#define NEC_ONE_SPACE   1687 //Uma longa lacuna silenciosa após NEC_BIT_MARK representa 1 binário 
#define NEC_ZERO_SPACE  562 //Uma lacuna curta silenciosa após NEC_BIT_MARK representa 0 binário

//Código NEC do projetor EPSON
const uint32_t EPSON_CODES[8] = {
    0xC1AA09F6UL, // Index 0: Button1 (PB0) - Power
    0xC1AA29D6UL, // Index 1: Button2 (PB1) - Source Search
    0xC1AA59A6UL, // Index 2: Button4 (PC0) - Menu
    0xC1AA21DEUL, // Index 3: Button5 (PC1) - Esc
    0xC1AA0DF2UL, // Index 4: Button6 (PC2) - Up
    0xC1AA4DB2UL, // Index 5: Button7 (PC3) - Down
    0xC1AA8D72UL, // Index 6: Button8 (PC4) - Enter
    0xC1AA11EEUL  // Index 7: Button9 (PC5) - Freeze / Mute / Vol+
};

// 0xC1AA31CEUL, // Index 2: Button3 (PB2) - HDMI / Computer

void gpio_init(void) {
    // 1. Pre-load PD1 HIGH antes de ativar as saídas para que o LED em PD1 por ser active-LOW continue apagado indicando que está no perfil 0 por padrão 
    LEDS_PORT |= 0x02; //0b00000010
    LEDS_DDR  |= 0x03; //0b00000011

    // 2. Configurando PB0..PB2 como entradas
    DDRB  &= ~BTN_PORTB_MASK;
    PORTB &= ~BTN_PORTB_MASK;

    // 3. Configurando PC0..PC5 como entradas
    DDRC  &= ~BTN_PORTC_MASK;
    PORTC &= ~BTN_PORTC_MASK;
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

    // modo CTC, Prescaler = 8 (0.5 µs por tick a 16 MHz)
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
        data <<= 1; //Os códigos vão sempre tendo shift para que a máscara sempre pega somente o MSB
    }

    ir_mark(NEC_BIT_MARK);//Stop bit
    ir_space(0);//Garantindo que o led fique apagado
}

/**
 * Scans all 9 buttons and returns index 0..8 if pressed, or -1 if none pressed.
 * 0..2 -> Button1..Button3 (PB0..PB2)
 * 3..8 -> Button4..Button9 (PC0..PC5)
 */
int8_t read_buttons(void) {
    // Invertendo os registradores dos PIN já que pressionar um botão leva puxa a linha LOW
    // Basicamente oq tiver pressionado é um 0 e o resto é 1 então tem q comparar com 0 para achar quem foi
    //PINB lê o valor atual dos 8 pinos do portB
    uint8_t b_state = (~PINB) & BTN_PORTB_MASK; //A inversão em PINB faz com que o pressionado vire um 1 e o resto 0 assim a márcara funciona
    uint8_t c_state = (~PINC) & BTN_PORTC_MASK;

    if (b_state) {
        for (uint8_t i = 0; i < 3; i++) {
            if (b_state & (1 << i)) {
                return i; // Returns 0..2
            }
        }
    }

    if (c_state) {
        for (uint8_t i = 0; i < 6; i++) {
            if (c_state & (1 << i)) {
                return i + 3; // Returns 3..8
            }
        }
    }

    return -1;
}

int main(void) {
    gpio_init();
    timer2_carrier_init();
    timer1_delay_init();

    // Ligando o LED que indica que o perfil padrão que é o 1
    LED_ON(EPSON_LED_PIN);

    while (1) {
        int8_t btn = read_buttons();

        if (btn >= 0) {
            // 20 ms debounce delay
            delay_ms_timer1(20);

            // Confirma se o botão ainda está pressionado
            if (read_buttons() == btn) {
                send_nec_frame(EPSON_CODES[btn]);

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
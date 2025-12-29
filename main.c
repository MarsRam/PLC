/*
 * eltex_dio_rev7.c
 *
 * Created: 11.12.2024 13:30:09
 */

/*
 êàðòà ðåãèñòðîâ modbus:
	 0x02: Discrete Inputs:
		 0 - 15:  (r) ñòàòóñ âõîäîâ (0: âûêë - 1: âêë)
	    16 - 31:  (r) ñòàòóñ âûõîäîâ (0: âûêë - 1: âêë)
	0x03: Holding Registers:
		0 - 15: (r/w) íàñòðîéêè âõîäîâ (1 - ïîä îáû÷íûé âûêëþ÷àòåëü, 2 - ïîä ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3 - ñîõðàíÿþùèé ñîñòîÿíèå äî ñëåäóþùåãî îïðîñà)
	   50 - 65: (r/w) íàñòðîéêè ïåðåìû÷åê âõîäîâ (0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïî ñðàáîòêå äàííîãî âõîäà)
	 100 - 115: (r/w) íàñòðîéêè âûõîäîâ (99 - íå íàñòðîåí, 0 - 15: - íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí, ïåðåä òåì êàê âêëþ÷àòü äàííûé âûõîä)
		   150: (r/w) àäðåñ óñòðîéñòâà (1 - 254)
		   151: (r/w) çàäåðæêà îïðîñà âõîäîâ (0 - 254)
		   200:   (r) ñòàòóñ èçìåíåíèÿ íàñòðîåê âõîäîâ (1: çàïèñàí â EEPROM, 255: íå çàïèñàí â EEPROM)
		   201:   (r) ñòàòóñ èçìåíåíèÿ íàñòðîåê ïåðåìû÷åê âõîäîâ (1: çàïèñàí â EEPROM, 255: íå çàïèñàí â EEPROM)
		   202:   (r) ñòàòóñ èçìåíåíèÿ íàñòðîåê âûõîäîâ (1: çàïèñàí â EEPROM, 255: íå çàïèñàí â EEPROM)
		   203:   (r) ñòàòóñ èçìåíåíèÿ íàñòðîåê àäðåñà óñòðîéñòâà èëè çàäåðæêè îïðîñà âõîäîâ (1: çàïèñàí â EEPROM, 255: íå çàïèñàí â EEPROM)
	0x05: Write Coil:
		0 - 15:  (w) ñòàòóñ âûõîäîâ (0: âûêë, 1: âêë)
	0x15: Write Coils:
		0 - 15:  (w) ñòàòóñ âûõîäîâ (0: âûêë, 1: âêë)
*/

#define F_CPU   11059200
#define BAUD    9600
#define BRC     ((F_CPU/16/BAUD) - 1)
#define RX_BUFFER_SIZE 64
#define TX_BUFFER_SIZE 64
#define DI_MODE_SIZE 16
#define DO_MODE_SIZE 16
#define SETTINGS_SIZE 2
#define MODIFIED_SIZE 4

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/eeprom.h>
#include <string.h>

unsigned char rxBuffer[RX_BUFFER_SIZE];
unsigned char txBuffer[TX_BUFFER_SIZE];
unsigned char di_mode[DI_MODE_SIZE];
unsigned char di_jumper[DI_MODE_SIZE];
unsigned char do_mode[DO_MODE_SIZE];
unsigned char settings[SETTINGS_SIZE];
unsigned char settings_temp[SETTINGS_SIZE];
unsigned char modified[MODIFIED_SIZE];
unsigned char reversePINF;

unsigned int txCRC;
unsigned int rxCRC;
unsigned char rxCRC_HIGH;
unsigned char rxCRC_LOW;

uint16_t currDIStatus_uint16;
uint16_t prevDIStatus_uint16;
uint16_t freezeInputStatus;
uint16_t coilModbus;
uint16_t startAddress;
uint16_t dataAddress;
uint16_t quantity;
uint16_t dataValue;

uint8_t txLength;
uint8_t rxLength;
uint8_t first_byte;
uint8_t isReceived;
uint8_t txCount;
uint8_t inputReadCycle;
uint8_t checkMbStatusCount;

uint16_t eeprom_di_mode_offset;
uint16_t eeprom_di_jumper_offset;
uint16_t eeprom_do_mode_offset;
uint16_t eeprom_settings_offset;
uint16_t eeprom_modified_offset;
uint16_t eeprom_offset_division;

void modbus_slave();
uint16_t getCRC(uint8_t *data, uint8_t length);
void addCRC(unsigned int a);
char getFCinExcResp(char a);
void exception(unsigned char slave_id, unsigned char func_code, unsigned char exc_code, uint8_t length);
void reset();
void sendToUsart();
void wrongFC();

int main(void) {
	
	settings[0] = 1;																//	slave ID of DIO
	settings[1] = 0;																//	input polling delay time
	
	DDRF = 0b00000000;																//	initialize input pins from 1 - 8
	DDRA = 0b00000000;																//	initialize input pins from 16 - 9
	DDRD |= (1 << DDB2) | (1 << DDB3) | (1 << DDB4);								//	initialize output pins 1 - 3
	DDRB |= (1 << DDB4) | (1 << DDB5) | (1 << DDB6);								//	initialize output pins 4 - 6
	DDRC |= (1 << DDB0) | (1 << DDB1) | (1 << DDB2) | (1 << DDB3) | (1 << DDB7);	//	initialize output pins 7 - 10, 14
	DDRE |= (1 << DDB3) | (1 << DDB4) | (1 << DDB5);								//	initialize output pins 11 - 13
	
	PORTF = 0b00000000;																//	reset input pins from 1 - 8
	PORTA = 0b00000000;																//	reset input pins from 16 - 9
	PORTD &= ~((1 << 2) | (1 << 3) | (1 << 4));										//	reset output pins 1 - 3
	PORTB &= ~((1 << 4) | (1 << 5) | (1 << 6));										//	reset output pins 4 - 6
	PORTC &= ~((1 << 0) | (1 << 1) | (1 << 2) | (1 << 3) | (1 << 7));				//	reset output pins 7 - 10, 14
	PORTE &= ~((1 << 3) | (1 << 4) | (1 << 5));										//	reset output pins 11 - 13
	
	UBRR0H = (BRC >> 8);															//	BAUD Rate HIGH byte
	UBRR0L =  BRC;																	//	BAUD Rate LOW byte
	UCSR0B = (1 << RXEN0)  | (1 << RXCIE0) | (1 << TXEN0);							//	RXEN0 - USART0:Receiver Enable, RXCIE0 - USART0:RX Complete Interrupt Enable, TXEN0 - USART0:Transmitter Enable
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);											//	UCSZm2, UCSZm1, UCSZm0 - defines number of data bits of USART
	
	TIMSK |= (1 << OCIE0);															//	TIMSK - Timer/Counter Interrupt Mask Register, OCIE0 - Timer/Counter0 Output Compare Match Interrupt Enable
	TCCR0 = 0b01000000;																//	WGM00 - 1, WGM01 - 0 (CTC: compares  with value of OCR0)
	OCR0= 128;																		//	TIMER0 Output Compare Register
	TCNT0 = 0;																		//	range 0 - 255
	
	TCCR2 = 0b00000101;																//	set CS02 - 1, CS00 - 1 (128 prescale)
	TCNT2 = 0;																		//	range 0 - 255
	
	WDTCR |= (1 << WDCE) | (1 << WDE);												//	Watchdog Timer Control Register
	WDTCR |= (1 << WDP2) | (1 << WDP1) | (1 << WDP0) | (0 << WDCE);					//	Watchdog Timer Control Register

	txLength = 0;
	rxLength = 0;
	isReceived = 0;
	first_byte = 1;
	coilModbus = 0;
	txCount = 0;
	inputReadCycle = 0;
	checkMbStatusCount = 0;
	reversePINF = 0;

	eeprom_offset_division = 50;
	eeprom_di_mode_offset = 0;
	eeprom_di_jumper_offset = eeprom_di_mode_offset + eeprom_offset_division;
	eeprom_do_mode_offset = eeprom_di_jumper_offset + eeprom_offset_division;
	eeprom_settings_offset = eeprom_do_mode_offset + eeprom_offset_division;
	eeprom_modified_offset = eeprom_settings_offset + eeprom_offset_division;

	eeprom_busy_wait();
	modified[eeprom_settings_offset / eeprom_offset_division] = eeprom_read_byte((uint8_t *)eeprom_modified_offset + (eeprom_settings_offset / eeprom_offset_division));
	if (modified[eeprom_settings_offset / eeprom_offset_division] == 1) {
		eeprom_busy_wait();
		eeprom_read_block(settings_temp, (const void *)eeprom_settings_offset, SETTINGS_SIZE);
		for (int i = 0; i < SETTINGS_SIZE; i++)
			if (settings_temp[i] != 0xFF) settings[i] = settings_temp[i];
	}
	eeprom_busy_wait();
	modified[eeprom_di_mode_offset / eeprom_offset_division] = eeprom_read_byte((uint8_t *)eeprom_modified_offset + (eeprom_di_mode_offset / eeprom_offset_division));
	if (modified[eeprom_di_mode_offset / eeprom_offset_division] == 1) {
		eeprom_busy_wait();
		eeprom_read_block(di_mode, (const void *)eeprom_di_mode_offset, DI_MODE_SIZE);
	} else {
		di_mode[0] = 1;		// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[1] = 1;		// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[2] = 1;		// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[3] = 1;		// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[4] = 1;		// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[5] = 1;		// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[6] = 1;		// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[7] = 1;		// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[8] = 1;		// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[9] = 1;		// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[10] = 1;	// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[11] = 1;	// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[12] = 1;	// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[13] = 1;	// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[14] = 1;	// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		di_mode[15] = 1;	// 0: íåò îñâåùåíèÿ, 1: îáû÷íûé âûêëþ÷àòåëü, 2: ñàìîâîçâðàòíûé âûêëþ÷àòåëü, 3: âûêëþ÷àòåëü, ñîõðàÿþùèé ñîñòîÿíèå äî ïåðâîãî îïðîñà
		/*
		unsigned char default_di_mode[DI_MODE_SIZE] = {0};
		memcpy(di_mode, default_di_mode, DI_MODE_SIZE);
		*/
		// memset(di_mode, 0, DI_MODE_SIZE);
	}
	eeprom_busy_wait();
	modified[eeprom_di_jumper_offset / eeprom_offset_division] = eeprom_read_byte((uint8_t *)eeprom_modified_offset + (eeprom_di_jumper_offset / eeprom_offset_division));
	if (modified[eeprom_di_jumper_offset / eeprom_offset_division] == 1) {
		eeprom_busy_wait();
		eeprom_read_block(di_jumper, (const void *)eeprom_di_jumper_offset, DI_MODE_SIZE);
	} else {
		di_jumper[0] = 0;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹1
		di_jumper[1] = 1;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹2
		di_jumper[2] = 2;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹3
		di_jumper[3] = 3;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹4
		di_jumper[4] = 4;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹5
		di_jumper[5] = 5;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹6
		di_jumper[6] = 6;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹7
		di_jumper[7] = 7;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹8
		di_jumper[8] = 8;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹9
		di_jumper[9] = 9;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹10
		di_jumper[10] = 10;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹11
		di_jumper[11] = 11;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹12
		di_jumper[12] = 12;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹13
		di_jumper[13] = 13;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹14
		di_jumper[14] = 14;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹15
		di_jumper[15] = 15;			// 0 - 15: íîìåð âûõîäà, êîòîðûé áóäåò âêëþ÷àòüñÿ ïðè èçìåíåíèè ñòàòóñà âõîäà ¹16
	}
	eeprom_busy_wait();
	modified[eeprom_do_mode_offset / eeprom_offset_division] = eeprom_read_byte((uint8_t *)eeprom_modified_offset + (eeprom_do_mode_offset / eeprom_offset_division));
	if (modified[eeprom_do_mode_offset / eeprom_offset_division] == 1) {
		eeprom_busy_wait();
		eeprom_read_block(do_mode, (const void *)eeprom_do_mode_offset, DO_MODE_SIZE);
	}
	else memset(do_mode, 99, DO_MODE_SIZE);
	/*
	do_mode[0] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[1] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[2] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[3] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[4] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[5] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[6] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[7] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[8] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[9] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[10] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[11] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[12] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[13] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[14] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	do_mode[15] = 99;		// 99: íå íàñòðîåí, 0 - 15: íîìåð âûõîäà, êîòîðûé äîëæåí áûòü îòêëþ÷åí ïåðåä òåì êàê âêëþ÷àòü, äàííûé âûõîä
	*/

	for(int i = 0; i < 8; i++) {										//	reverse bit order of PINF
		if (!(PINA & (1 << (7 - i)))) reversePINF &= ~(1 << i);
		else reversePINF |= (1 << i);
	}

	prevDIStatus_uint16 = ~((PINA * 256) + reversePINF);				//	first cycle input states
	currDIStatus_uint16 = ~((PINA * 256) + reversePINF);				//	first cycle input states
	freezeInputStatus = 0;
	
	sei();																// Enable Global Interrupt
	
	while(1) {
		//-----------------------------------output status starts----------------------------------//
		PORTD = coilModbus << 2;
		PORTC = coilModbus >> 6;
		if(coilModbus & (1 << 3))
			PORTB |= (1 << 4);
		else
			PORTB &= ~(1 << 4);
		if(coilModbus & (1 << 4))
			PORTB |= (1 << 5);
		else
			PORTB &= ~(1 << 5);
		if(coilModbus & (1 << 5))
			PORTB |= (1 << 6);
		else
			PORTB &= ~(1 << 6);
		if(coilModbus & (1 << 10))
			PORTE |= (1 << 3);
		else
			PORTE &= ~(1 << 3);
		if(coilModbus & (1 << 11))
			PORTE |= (1 << 4);
		else
			PORTE &= ~(1 << 4);
		if(coilModbus & (1 << 12))
			PORTE |= (1 << 5);
		else
			PORTE &= ~(1 <<5);
		//-----------------------------------output status ends------------------------------------//
		for(int i = 0; i < DI_MODE_SIZE; i++) {
			if(currDIStatus_uint16 & (1 << i)) {
				if(!(prevDIStatus_uint16 & (1 << i))) {
					prevDIStatus_uint16 |= (1 << i);
					if(di_mode[i] != 0) {
						if(di_mode[i] == 1 || di_mode[i] == 2) coilModbus ^= (1 << di_jumper[i]);
						else if(di_mode[i] == 3) freezeInputStatus |= (1 << i);
					}
				}
			}
			else {
				if(prevDIStatus_uint16 & (1 << i)) {
					if(di_mode[i] != 3) {
						prevDIStatus_uint16 &= ~(1 << i);
						if(di_mode[i] == 1) coilModbus ^= (1 << di_jumper[i]);
					}
					else {
						if(!(freezeInputStatus & (1 << i))) prevDIStatus_uint16 &= ~(1 << i);
					}
				}
			}
		}
		if(TCNT2 == 255) {
			if(inputReadCycle >= settings[1]) {
				for(int i = 0; i < 8; i++) {						//	reverse bit order of PINF
					if ((PINF & (1 << (7 - i))) == 0) reversePINF &= ~(1 << i);
					else reversePINF |= (1 << i);
				}
				currDIStatus_uint16 = ~((PINA * 256) + reversePINF);// read PINF (lower byte) and PINA (higher byte) then concatenate
				inputReadCycle = 0;
			}
			else inputReadCycle++;
			if(!(PORTE & (1 << 2))) checkMbStatusCount++;
			else checkMbStatusCount = 0;
			TCNT2 = 0;
		}
		if(checkMbStatusCount >= 10) {
			checkMbStatusCount = 0;
		}
		modbus_slave();
		asm("WDR");													//	reset Watchdog Timer
	}
}

ISR(USART0_RX_vect) {												//	executes when USART0 receive byte
	PORTE &= ~(1 << 4);												//	set RX_LED pin
	TCNT0 = 0;
	if(first_byte) {
		first_byte = 0;
		TCCR0 = 0b01000101;
	}
	if (rxLength < RX_BUFFER_SIZE) {
		rxBuffer[rxLength] = UDR0;
		rxLength++;
	}
	else reset();
}

ISR(TIMER0_COMP_vect) {
	TCCR0 = 0b01000000;
	isReceived = 1;
	PORTE |= (1 << 4);												//	reset RX_LED pin
}

void sendToUsart() {
	isReceived = 0;
	txCRC = getCRC(txBuffer, txLength);
	addCRC(txCRC);
	UCSR0B |= (1 << UDRIE0);										//	enables UDRIE0 - USART0 Data Register Empty Interrupt Enable
}

void wrongFC() {
	isReceived = 0;
	UCSR0B |= (1 << UDRIE0);										//	enables UDRIE0 - USART0 Data Register Empty Interrupt Enable
}

ISR(USART0_UDRE_vect) {												//	executes when UDRIE0 register is set to 1 to send data to UART
	if(txLength > txCount) {
		PORTE &= ~(1 << 5);											//	set TX_LED pin
		UDR0 = txBuffer[txCount];
		txCount++;
	} else {
		UCSR0B &= ~(1 << UDRIE0);									//	disables UDRIE0 - USART Data Register Empty Interrupt Enable
		UCSR0B |= (1 << TXCIE0);									//	calls TX Interrupt TXCIE0
	}
}

ISR(USART0_TX_vect) {												//	executes when TXCIE0 register is set to 1 after completing sending data to UART
	PORTE |= (1 << 5);												//	reset TX_LED_pin
	reset();
	UCSR0B &= ~(1 << TXCIE0);										//	disables TX Interrupt TXCIE0
}

void reset() {
	rxLength = 0;
	txLength = 0;
	txCount = 0;
	first_byte = 1;
	isReceived = 0;
}

void modbus_slave() {
	if(!isReceived) return;
	
	rxCRC = getCRC(rxBuffer, rxLength - 2);
	rxCRC_HIGH = rxCRC;
	rxCRC_LOW = rxCRC >> 8;
	if((rxBuffer[rxLength - 2] != rxCRC_HIGH) || (rxBuffer[rxLength - 1] != rxCRC_LOW)) {
		reset();
		return;
	}
	
	if(rxBuffer[0] != settings[0] && rxBuffer[0] != 0) {			//	check slave_id
		reset();
		return;
	}
	
	txBuffer[0] = settings[0];
	txLength++;
	switch(rxBuffer[1]) {
			//-------------------------------------read discrete inputs function starts-----------------------------------------------//
		case 0x02:
			if(!rxBuffer[0]) return;
			txBuffer[1] = rxBuffer[1];
			txLength++;
			startAddress = (rxBuffer[2] * 256) + rxBuffer[3];
			if(startAddress >= 0 && startAddress < (DI_MODE_SIZE + DO_MODE_SIZE)) {
				quantity = (rxBuffer[4] * 256) + rxBuffer[5];
				if((quantity + startAddress) <= (DI_MODE_SIZE + DO_MODE_SIZE)) {
					if(quantity <= 8) {
						txBuffer[2] = 1;
						txLength += 2;
					} else if(quantity > 8 && quantity <= 16) {
						txBuffer[2] = 2;
						txLength += 3;
					} else if(quantity > 16 && quantity <= 24) {
						txBuffer[2] = 3;
						txLength += 4;
					} else {
						txBuffer[2] = 4;
						txLength += 5;
					}
					for(int i = 0; i < quantity; i++) {
						if(i < 8) {
							if(prevDIStatus_uint16 & (1 << (i + startAddress))) txBuffer[3] |= (1 << i);
							else txBuffer[3] &= ~(1 << i);
						} else if(i >= 8 && i < 16) {
							if(prevDIStatus_uint16 & (1 << (i + startAddress))) txBuffer[4] |= (1 << (i - 8));
							else txBuffer[4] &= ~(1 << (i - 8));
						} else if(i >= 16 && i < 24) {
							if(coilModbus & (1 << ((i - 16) + startAddress))) txBuffer[5] |= (1 << (i - 16));
							else txBuffer[5] &= ~(1 << (i - 16));
						} else {
							if(coilModbus & (1 << ((i - 16) + startAddress))) txBuffer[6] |= (1 << (i - 24));
							else txBuffer[6] &= ~(1 << (i - 24));
						}
					}
					sendToUsart();
					freezeInputStatus = 0;
				}
				else exception(txBuffer[0], 0x82, 0x02, 3);
			}
			else exception(txBuffer[0], 0x82, 0x02, 3);
			break;
			//-------------------------------------read discrete inputs function ends-------------------------------------------------//
			//------------------------------------read holding registers function starts----------------------------------------------//
		case 0x03:
			if(!rxBuffer[0]) return;
			txBuffer[1] = rxBuffer[1];
			txLength++;
			startAddress = (rxBuffer[2] * 256) + rxBuffer[3];
			if(startAddress >= eeprom_di_mode_offset && startAddress < (eeprom_di_mode_offset + DI_MODE_SIZE)) {
				quantity = (rxBuffer[4] * 256) + rxBuffer[5];
				if(((quantity + (startAddress - eeprom_di_mode_offset)) <= DI_MODE_SIZE) && quantity <= 8) {
					txBuffer[2] = rxBuffer[5] * 2;
					txLength++;
					for(int i = 0; i < quantity; i++) {
						txBuffer[3 + 2*i] = di_mode[startAddress - eeprom_di_mode_offset + i] >> 8;
						txBuffer[3 + 2*i + 1] = di_mode[startAddress - eeprom_di_mode_offset + i];
						txLength += 2;
					}
					sendToUsart();
				}
				else exception(txBuffer[0], 0x83, 0x02, 3);
			} else if(startAddress >= eeprom_di_jumper_offset && startAddress < (eeprom_di_jumper_offset + DI_MODE_SIZE)) {											//	check start address
				quantity = (rxBuffer[4] * 256) + rxBuffer[5];
				if(((quantity + (startAddress - eeprom_di_jumper_offset)) <= DI_MODE_SIZE) && quantity <= 8) {
					txBuffer[2] = rxBuffer[5] * 2;
					txLength++;
					for(int i = 0; i < quantity; i++) {
						txBuffer[3 + 2*i] = di_jumper[startAddress - eeprom_di_jumper_offset + i] >> 8;
						txBuffer[3 + 2*i + 1] = di_jumper[startAddress - eeprom_di_jumper_offset + i];
						txLength += 2;
					}
					sendToUsart();
				}
				else exception(txBuffer[0], 0x83, 0x02, 3);
			} else if(startAddress >= eeprom_do_mode_offset && startAddress < (eeprom_do_mode_offset + DO_MODE_SIZE)) {
				quantity = (rxBuffer[4] * 256) + rxBuffer[5];
				if(((quantity + startAddress) <= (eeprom_do_mode_offset + DO_MODE_SIZE)) && quantity <= 8) {
					txBuffer[2] = rxBuffer[5] * 2;
					txLength++;
					for(int i = 0; i < quantity; i++) {
						txBuffer[3 + 2*i] = do_mode[(startAddress - eeprom_do_mode_offset) + i] >> 8;
						txBuffer[3 + 2*i + 1] = do_mode[(startAddress - eeprom_do_mode_offset) + i];
						txLength += 2;
					}
					sendToUsart();
				}
				else exception(txBuffer[0], 0x83, 0x02, 3);
			} else if(startAddress >= eeprom_settings_offset && startAddress < (eeprom_settings_offset + SETTINGS_SIZE)) {
				quantity = (rxBuffer[4] * 256) + rxBuffer[5];
				if((quantity + startAddress) <= (eeprom_settings_offset + SETTINGS_SIZE)) {
					txBuffer[2] = rxBuffer[5] * 2;
					txLength++;
					for(int i = 0; i < quantity; i++) {
						txBuffer[3 + 2*i] = settings[startAddress - eeprom_settings_offset + i] >> 8;
						txBuffer[3 + 2*i + 1] = settings[startAddress - eeprom_settings_offset + i];
						txLength += 2;
					}
					sendToUsart();
				}
				else exception(txBuffer[0], 0x83, 0x02, 3);
			} else if(startAddress >= eeprom_modified_offset && startAddress < (eeprom_modified_offset + MODIFIED_SIZE)) {
				quantity = (rxBuffer[4] * 256) + rxBuffer[5];
				if((quantity + startAddress) <= (eeprom_modified_offset + MODIFIED_SIZE)) {
					txBuffer[2] = rxBuffer[5] * 2;
					txLength++;
					for(int i = 0; i < quantity; i++) {
						txBuffer[3 + 2*i] = modified[startAddress - eeprom_modified_offset + i] >> 8;
						txBuffer[3 + 2*i + 1] = modified[startAddress - eeprom_modified_offset + i];
						txLength += 2;
					}
					sendToUsart();
				}
				else exception(txBuffer[0], 0x83, 0x02, 3);
			}
			else exception(txBuffer[0], 0x83, 0x02, 3);
			break;
			//------------------------------------read holding registers function ends----------------------------------------------//
			//------------------------------------read input registers function starts----------------------------------------------//
		/*case 0x04:
			if(!rxBuffer[0]) return;
			txBuffer[1] = 0x04;
			txLength++;
			startAddress = (rxBuffer[2] * 256) + rxBuffer[3];
			if(startAddress <= 31) {
				quantity = (rxBuffer[4] * 256) + rxBuffer[5];
				if(((quantity + startAddress) <= 32) && quantity <= 8) {
					txBuffer[2] = rxBuffer[5] * 2;
					txLength++;
					for(int i = 0; i < quantity; i++) {
						txBuffer[3 + 2*i] = di_mode[startAddress + i] >> 8;
						txBuffer[3 + 2*i + 1] = di_mode[startAddress + i];
						txLength += 2;
					}
					sendToUsart();
				}
				else exception(txBuffer[0], 0x83, 0x02, 3);
			}
			else exception(txBuffer[0], 0x83, 0x02, 3);
			break;*/
			//--------------------------------------read input registers function ends----------------------------------------------//
		case 0x05:
			//--------------------------------------write single coil function starts-----------------------------------------------//
			if(!rxBuffer[0]) return;
			txBuffer[1] = rxBuffer[1];
			txLength++;
			dataAddress = (rxBuffer[2] * 256) + rxBuffer[3];
			if(dataAddress < DO_MODE_SIZE) {
				txBuffer[2] = rxBuffer[2];
				txLength++;
				txBuffer[3] = rxBuffer[3];
				txLength++;
				dataValue = (rxBuffer[4] * 256) + rxBuffer[5];
				if(dataValue == 0xFF00 || dataValue == 0x0000) {
					if(dataValue == 0xFF00) {
						if(do_mode[dataAddress] >= 0 && do_mode[dataAddress] < DO_MODE_SIZE) coilModbus &= ~(1 << (do_mode[dataAddress]));
						coilModbus |= (1 << dataAddress);
					}
					else if(dataValue == 0x0000) coilModbus &= ~(1 << dataAddress);
					txBuffer[4] = rxBuffer[4];
					txLength++;
					txBuffer[5] = rxBuffer[5];
					txLength++;
					sendToUsart();
				}
				else exception(txBuffer[0], 0x85, 0x03, 3);
			}
			else exception(txBuffer[0], 0x85, 0x03, 3);
			break;
			//----------------------------------------write single coil function ends-------------------------------------------------//
		case 0x06:
			//-----------------------------------write single holding register function starts----------------------------------------//
			txBuffer[1] = 0x06;
			txLength++;
			dataAddress = (rxBuffer[2] * 256) + rxBuffer[3];
			txBuffer[2] = rxBuffer[2];
			txLength++;
			txBuffer[3] = rxBuffer[3];
			txLength++;
			if(dataAddress >= eeprom_di_mode_offset && dataAddress < (eeprom_di_mode_offset + DI_MODE_SIZE)) {
				dataValue = (rxBuffer[4] * 256) + rxBuffer[5];
				if(dataValue >= 0 && dataValue < 4) {
					txBuffer[4] = rxBuffer[4];
					txLength++;
					txBuffer[5] = rxBuffer[5];
					txLength++;
					di_mode[dataAddress - eeprom_di_mode_offset] = dataValue;
					if(modified[eeprom_di_mode_offset / eeprom_offset_division] == 1) {
						eeprom_busy_wait();
						eeprom_update_byte((uint8_t *)(eeprom_di_mode_offset + (dataAddress - eeprom_di_mode_offset)), di_mode[dataAddress - eeprom_di_mode_offset]);
					} else {
						eeprom_busy_wait();
						eeprom_update_block(di_mode, (void *)eeprom_di_mode_offset, DI_MODE_SIZE);
						eeprom_busy_wait();
						eeprom_update_byte((uint8_t *)(eeprom_modified_offset + (eeprom_di_mode_offset / eeprom_offset_division)), 1);
					}
					if (rxBuffer[0] != 0) sendToUsart();
				}
				else exception(txBuffer[0], 0x86, 0x03, 3);
			} else if(dataAddress >= eeprom_di_jumper_offset && dataAddress < (eeprom_di_jumper_offset + DI_MODE_SIZE)) {
				dataValue = (rxBuffer[4] * 256) + rxBuffer[5];
				if(dataValue >= 0 && dataValue < DO_MODE_SIZE) {
					txBuffer[4] = rxBuffer[4];
					txLength++;
					txBuffer[5] = rxBuffer[5];
					txLength++;
					di_jumper[dataAddress - eeprom_di_jumper_offset] = dataValue;
					if(modified[eeprom_di_jumper_offset / eeprom_offset_division] == 1) {
						eeprom_busy_wait();
						eeprom_update_byte((uint8_t *)(eeprom_di_jumper_offset + (dataAddress - eeprom_di_jumper_offset)), di_jumper[dataAddress - eeprom_di_jumper_offset]);
					} else {
						eeprom_busy_wait();
						eeprom_update_block(di_jumper, (void *)eeprom_di_jumper_offset, DI_MODE_SIZE);
						eeprom_busy_wait();
						eeprom_update_byte((uint8_t *)(eeprom_modified_offset + (eeprom_di_jumper_offset / eeprom_offset_division)), 1);
					}
					if (rxBuffer[0] != 0) sendToUsart();
				}
				else exception(txBuffer[0], 0x86, 0x03, 3);
			} else if(dataAddress >= eeprom_do_mode_offset && dataAddress < (eeprom_do_mode_offset + DO_MODE_SIZE)) {
				dataValue = (rxBuffer[4] * 256) + rxBuffer[5];
				if((dataValue >= 0 && dataValue < DO_MODE_SIZE && (dataAddress - eeprom_do_mode_offset) != dataValue) || dataValue == 99) {
					txBuffer[4] = rxBuffer[4];
					txLength++;
					txBuffer[5] = rxBuffer[5];
					txLength++;
					do_mode[dataAddress - eeprom_do_mode_offset] = dataValue;
					if(modified[eeprom_do_mode_offset / eeprom_offset_division] == 1) {
						eeprom_busy_wait();
						eeprom_update_byte((uint8_t *)(eeprom_do_mode_offset + (dataAddress - eeprom_do_mode_offset)), do_mode[dataAddress - eeprom_do_mode_offset]);
					} else {
						eeprom_busy_wait();
						eeprom_update_block(do_mode, (void *)eeprom_do_mode_offset, DO_MODE_SIZE);
						eeprom_busy_wait();
						eeprom_update_byte((uint8_t *)(eeprom_modified_offset + (eeprom_do_mode_offset / eeprom_offset_division)), 1);
					}
					if (rxBuffer[0] != 0) sendToUsart();
				}
				else exception(txBuffer[0], 0x86, 0x03, 3);
			} else if (dataAddress >= eeprom_settings_offset && dataAddress < (eeprom_settings_offset + SETTINGS_SIZE)) {
				dataValue = (rxBuffer[4] * 256) + rxBuffer[5];
				if((dataValue > 0 && dataValue < 255) || (dataValue == 0 && dataAddress == eeprom_settings_offset + 1)) {
					txBuffer[4] = rxBuffer[4];
					txLength++;
					txBuffer[5] = rxBuffer[5];
					txLength++;
					if(dataAddress == eeprom_settings_offset) {
						settings[0] = dataValue;
						eeprom_busy_wait();
						eeprom_update_byte((uint8_t *)eeprom_settings_offset, settings[0]);
					} else if(dataAddress == eeprom_settings_offset + 1) {
						settings[1] = dataValue;
						eeprom_busy_wait();
						eeprom_update_byte((uint8_t *)eeprom_settings_offset + 1, settings[1]);
					}
					eeprom_busy_wait();
					eeprom_update_byte((uint8_t *)(eeprom_modified_offset + (eeprom_settings_offset / eeprom_offset_division)), 1);
					if (rxBuffer[0] != 0) sendToUsart();
				}
				else exception(txBuffer[0], 0x86, 0x03, 3);
			}
			else exception(txBuffer[0], 0x86, 0x03, 3);
			break;
			//--------------------------------------write single holding register function ends---------------------------------------//
		case 0x0F:
			//--------------------------------------------write multiple coils starts-------------------------------------------------//
			if(!rxBuffer[0]) return;
			txBuffer[1] = rxBuffer[1];
			txLength++;
			startAddress = (rxBuffer[2] * 256) + rxBuffer[3];
			if(startAddress >= 0 && startAddress < DO_MODE_SIZE) {
				txBuffer[2] = rxBuffer[2];
				txLength++;
				txBuffer[3] = rxBuffer[3];
				txLength++;
				quantity = (rxBuffer[4] * 256) + rxBuffer[5];
				if((quantity + startAddress) <= DO_MODE_SIZE) {
					txBuffer[4] = rxBuffer[4];
					txLength++;
					txBuffer[5] = rxBuffer[5];
					txLength++;
					if(rxBuffer[6] == 2) {
						for(int i = 0; i < (DO_MODE_SIZE / 2); i++) {
							if(rxBuffer[7] & (1 << i)) {
								if(do_mode[i] >= 0 && do_mode[i] <= DO_MODE_SIZE) {
									if(coilModbus & (1 << do_mode[i])) {
										coilModbus &= ~(1 << do_mode[i]);
										if (do_mode[i] < 8) rxBuffer[7] &= ~(1 << do_mode[i]);
										else rxBuffer[8] &= ~(1 << (do_mode[i] - 8));
									}
								}
								coilModbus |= (1 << i);
							}
							else coilModbus &= ~(1 << i);
							if(rxBuffer[8] & (1 << i)) {
								if(do_mode[i + 8] >= 0 && do_mode[i + 8] <= DO_MODE_SIZE) {
									if(coilModbus & (1 << do_mode[i + 8])) {
										coilModbus &= ~(1 << do_mode[i + 8]);
										if (do_mode[i] < 8) rxBuffer[7] &= ~(1 << do_mode[i + 8]);
										else rxBuffer[8] &= ~(1 << (do_mode[i + 8] - 8));
									}
								}
								coilModbus |= (1 << (i + 8));
							}
							else coilModbus &= ~(1 << (i + 8));
						}
					}
					sendToUsart();
				}
				else exception(txBuffer[0], 0x86, 0x03, 3);
			}
			else exception(txBuffer[0], 0x86, 0x03, 3);
			break;
			//--------------------------------------write multiple coils function ends------------------------------------------------//
		/*case 0x10:
			//------------------------------------write holding registers function starts---------------------------------------------//
			if(!rxBuffer[0]) return;
			txBuffer[1] = rxBuffer[1];
			txLength++;
			startAddress = (rxBuffer[2] * 256) + rxBuffer[3];
			txBuffer[2] = rxBuffer[2];
			txLength++;
			txBuffer[3] = rxBuffer[3];
			txLength++;
			if(startAddress <= 31) {
				quantity = (rxBuffer[4] * 256) + rxBuffer[5];
				txBuffer[4] = rxBuffer[4];
				txLength++;
				txBuffer[5] = rxBuffer[5];
				txLength++;
				if((quantity + startAddress) <= 32) {
					for(int i = 0; i < quantity; i++) {
						di_mode[startAddress + i] = (rxBuffer[7 + i*2] * 256) + rxBuffer[7 + i*2 + 1];
					}
					sendToUsart();
				}
				else reset();
			}
			else reset();
			break;*/
			//--------------------------------------write holding registers function ends----------------------------------------------//
		default:
			txBuffer[0] = rxBuffer[0];
			txLength++;
			txBuffer[1] = getFCinExcResp(rxBuffer[1]);
			txLength++;
			if(txBuffer[1] != 0xFF) {
				txBuffer[txLength] = 0x01;											//	0x01 - Illegal Function
				txLength++;
				txCRC = getCRC(txBuffer, txLength);
				txBuffer[txLength] = txCRC;
				txLength++;
				txBuffer[txLength] = txCRC >> 8;
				txLength++;
				wrongFC();
			}
			else reset();
			break;
	}
}

const uint16_t crc_table[256] = {
	0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
	0xC601, 0x06C0, 0x0780, 0xC741, 0x0500, 0xC5C1, 0xC481, 0x0440,
	0xCC01, 0x0CC0, 0x0D80, 0xCD41, 0x0F00, 0xCFC1, 0xCE81, 0x0E40,
	0x0A00, 0xCAC1, 0xCB81, 0x0B40, 0xC901, 0x09C0, 0x0880, 0xC841,
	0xD801, 0x18C0, 0x1980, 0xD941, 0x1B00, 0xDBC1, 0xDA81, 0x1A40,
	0x1E00, 0xDEC1, 0xDF81, 0x1F40, 0xDD01, 0x1DC0, 0x1C80, 0xDC41,
	0x1400, 0xD4C1, 0xD581, 0x1540, 0xD701, 0x17C0, 0x1680, 0xD641,
	0xD201, 0x12C0, 0x1380, 0xD341, 0x1100, 0xD1C1, 0xD081, 0x1040,
	0xF001, 0x30C0, 0x3180, 0xF141, 0x3300, 0xF3C1, 0xF281, 0x3240,
	0x3600, 0xF6C1, 0xF781, 0x3740, 0xF501, 0x35C0, 0x3480, 0xF441,
	0x3C00, 0xFCC1, 0xFD81, 0x3D40, 0xFF01, 0x3FC0, 0x3E80, 0xFE41,
	0xFA01, 0x3AC0, 0x3B80, 0xFB41, 0x3900, 0xF9C1, 0xF881, 0x3840,
	0x2800, 0xE8C1, 0xE981, 0x2940, 0xEB01, 0x2BC0, 0x2A80, 0xEA41,
	0xEE01, 0x2EC0, 0x2F80, 0xEF41, 0x2D00, 0xEDC1, 0xEC81, 0x2C40,
	0xE401, 0x24C0, 0x2580, 0xE541, 0x2700, 0xE7C1, 0xE681, 0x2640,
	0x2200, 0xE2C1, 0xE381, 0x2340, 0xE101, 0x21C0, 0x2080, 0xE041,
	0xA001, 0x60C0, 0x6180, 0xA141, 0x6300, 0xA3C1, 0xA281, 0x6240,
	0x6600, 0xA6C1, 0xA781, 0x6740, 0xA501, 0x65C0, 0x6480, 0xA441,
	0x6C00, 0xACC1, 0xAD81, 0x6D40, 0xAF01, 0x6FC0, 0x6E80, 0xAE41,
	0xAA01, 0x6AC0, 0x6B80, 0xAB41, 0x6900, 0xA9C1, 0xA881, 0x6840,
	0x7800, 0xB8C1, 0xB981, 0x7940, 0xBB01, 0x7BC0, 0x7A80, 0xBA41,
	0xBE01, 0x7EC0, 0x7F80, 0xBF41, 0x7D00, 0xBDC1, 0xBC81, 0x7C40,
	0xB401, 0x74C0, 0x7580, 0xB541, 0x7700, 0xB7C1, 0xB681, 0x7640,
	0x7200, 0xB2C1, 0xB381, 0x7340, 0xB101, 0x71C0, 0x7080, 0xB041,
	0x5000, 0x90C1, 0x9181, 0x5140, 0x9301, 0x53C0, 0x5280, 0x9241,
	0x9601, 0x56C0, 0x5780, 0x9741, 0x5500, 0x95C1, 0x9481, 0x5440,
	0x9C01, 0x5CC0, 0x5D80, 0x9D41, 0x5F00, 0x9FC1, 0x9E81, 0x5E40,
	0x5A00, 0x9AC1, 0x9B81, 0x5B40, 0x9901, 0x59C0, 0x5880, 0x9841,
	0x8801, 0x48C0, 0x4980, 0x8941, 0x4B00, 0x8BC1, 0x8A81, 0x4A40,
	0x4E00, 0x8EC1, 0x8F81, 0x4F40, 0x8D01, 0x4DC0, 0x4C80, 0x8C41,
	0x4400, 0x84C1, 0x8581, 0x4540, 0x8701, 0x47C0, 0x4680, 0x8641,
	0x8201, 0x42C0, 0x4380, 0x8341, 0x4100, 0x81C1, 0x8081, 0x4040
};

uint16_t getCRC(uint8_t *data, uint8_t length) {
	uint16_t crc = 0xFFFF;
	while (length--) crc = (crc >> 8) ^ crc_table[(crc ^ *data++) & 0xFF];
	return crc;
}

void addCRC(unsigned int crc) {
	txBuffer[txLength++] = crc;
	txBuffer[txLength++] = crc >> 8;
}

char getFCinExcResp(char funcCode) {
	char ret;
	switch(funcCode) {
		case 0x04:
			ret = 0x84;
			break;
		case 0x06:
			ret = 0x86;
			break;
		case 0x0F:
			ret = 0x8F;
			break;
		default:
			ret = 0xFF;
			break;
	}
	return ret;
}

void exception(unsigned char slave_id, unsigned char func_code, unsigned char exc_code, uint8_t length) {
	txBuffer[0] = slave_id;
	txBuffer[1] = func_code;
	txBuffer[2] = exc_code;
	txLength = length;
	sendToUsart();

}

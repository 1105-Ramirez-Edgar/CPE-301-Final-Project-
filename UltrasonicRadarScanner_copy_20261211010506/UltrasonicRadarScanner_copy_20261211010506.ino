//Edgar Ramirez Aceves

#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>

enum SystemState { OFF, IDLE, SCANNING, MANUAL, ACTIVE, ERROR_STATE };
void changeState(SystemState newState);
volatile uint8_t onPressed = 0;
uint8_t resetWaitingForOn = 0;
volatile uint32_t systemMilliseconds = 0;
SystemState currentState = OFF;
SystemState previousOperatingState = SCANNING;
#define OFF_BUTTON     PA2
#define RESET_BUTTON   PA3
#define MANUAL_BUTTON  PA4
#define TRIG_PIN       PA0
#define ECHO_PIN       PA1
#define SERVO_PIN      PH3
#define BLUE_LED       PC7
#define YELLOW_LED     PC6
#define RED_LED        PC4
#define WHITE_LED      PC3
#define GREEN_LED      PC2
uint32_t lastSensorRead = 0;
uint32_t lastLCDUpdate = 0;
uint32_t lastScanStep = 0;
uint32_t lastLogUpdate = 0;
uint32_t idleStart = 0;
uint32_t activeStart = 0;
uint32_t sensorInhibitUntil = 0;
const uint16_t DETECTION_DISTANCE = 30;
const uint16_t CLEAR_DISTANCE = 35;
uint16_t distanceCM = 0;
uint16_t detectedDistanceCM = 0;
uint8_t objectDetected = 0;
uint8_t clearReadings = 0;
uint8_t servoAngle = 180;
int8_t scanDirection = -1;
uint8_t servoEnabled = 0;
uint8_t sensorFault = 0;
uint8_t consecutiveSensorFaults = 0;
const uint8_t SENSOR_FAULT_LIMIT = 3;
uint8_t rtcErrorStatus = 0;
uint8_t rtcTimedOut = 0;
uint32_t lastButtonSample = 0;
struct Button {
  uint8_t stableState;
  uint8_t previousReading;
  uint8_t counter;
  uint8_t pressed;
};
void updateButton(Button *button, uint8_t reading);
Button offButton = {1, 1, 0, 0};
Button resetButton = {1, 1, 0, 0};
Button manualButton = {1, 1, 0, 0};
ISR(INT4_vect) {
  onPressed = 1;
}
ISR(TIMER3_COMPA_vect) {
  systemMilliseconds++;
}
uint32_t millisRegister() {
  uint32_t value;
  uint8_t oldSREG = SREG;
  cli();
  value = systemMilliseconds;
  SREG = oldSREG;
  return value;
}
void waitMicroseconds(uint16_t us) {
  uint16_t target = us * 2;
  TCNT4 = 0;
  while (TCNT4 < target) {}
}
void waitMilliseconds(uint16_t ms) {
  uint32_t start = millisRegister();
  while (millisRegister() - start < ms) {}
}
ISR(TIMER1_COMPA_vect) {
  if (servoEnabled) {
    PORTH |= (1 << SERVO_PIN);
  }
}
ISR(TIMER1_COMPB_vect) {
  PORTH &= ~(1 << SERVO_PIN);
}
void setServoAngle(uint8_t angle) {
  if (angle > 180) angle = 180;
  servoAngle = angle;
  OCR1B = 2000 + ((uint32_t)angle * 2000) / 180;
}
void startServo() {
  servoEnabled = 1;
  setServoAngle(servoAngle);
  TIMSK1 |= (1 << OCIE1A) | (1 << OCIE1B);
}
void stopServo() {
  servoEnabled = 0;
  TIMSK1 &= ~((1 << OCIE1A) | (1 << OCIE1B));
  PORTH &= ~(1 << SERVO_PIN);
}
void UART_init() {
  UBRR0H = 0;
  UBRR0L = 103;
  UCSR0A = 0;
  UCSR0B = (1 << TXEN0) | (1 << RXEN0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}
void UART_sendChar(char data) {
  while (!(UCSR0A & (1 << UDRE0)));
  UDR0 = data;
}
void UART_sendString(const char *str) {
  while (*str) {
    UART_sendChar(*str++);
  }
}
void UART_sendNumber(uint16_t number) {
  char digits[5];
  uint8_t count = 0;
  do { digits[count++] = '0' + number % 10; number /= 10; } while (number && count < 5);
  while (count) UART_sendChar(digits[--count]);
}
void TWI_init() {
  DDRD &= ~((1 << PD1) | (1 << PD0));
  PORTD |= (1 << PD1) | (1 << PD0);
  TWSR = 0;
  TWBR = 72;  // 100 kHz I2C clock at 16 MHz
  TWCR = (1 << TWEN);
}
uint8_t TWI_wait() {
  uint32_t timeout = 60000;
  while (!(TWCR & (1 << TWINT)) && timeout) {
    timeout--;
  }
  if (timeout == 0) {
    rtcErrorStatus = TWSR & 0xF8;
    rtcTimedOut = 1;
    return 0;
  }
  return 1;
}
uint8_t TWI_start(uint8_t address) {
  TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
  if (!TWI_wait()) return 0;
  uint8_t status = TWSR & 0xF8;
  if (status != 0x08 && status != 0x10) {
    rtcErrorStatus = status;
    return 0;
  }
  TWDR = address;
  TWCR = (1 << TWINT) | (1 << TWEN);
  if (!TWI_wait()) return 0;
  status = TWSR & 0xF8;
  if (address & 0x01) {
    if (status != 0x40) {
      rtcErrorStatus = status;
      return 0;
    }
  } else {
    if (status != 0x18) {
      rtcErrorStatus = status;
      return 0;
    }
  }
  return 1;
}
void TWI_stop() {
  TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO);
}
uint8_t TWI_write(uint8_t data) {
  TWDR = data;
  TWCR = (1 << TWINT) | (1 << TWEN);
  if (!TWI_wait()) return 0;
  uint8_t status = TWSR & 0xF8;
  if (status != 0x28) {
    rtcErrorStatus = status;
    return 0;
  }
  return 1;
}
uint8_t TWI_readACK(uint8_t *value) {
  TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA);
  if (!TWI_wait()) return 0;
  uint8_t status = TWSR & 0xF8;
  if (status != 0x50) {
    rtcErrorStatus = status;
    return 0;
  }
  *value = TWDR;
  return 1;
}
uint8_t TWI_readNACK(uint8_t *value) {
  TWCR = (1 << TWINT) | (1 << TWEN);
  if (!TWI_wait()) return 0;
  uint8_t status = TWSR & 0xF8;
  if (status != 0x58) {
    rtcErrorStatus = status;
    return 0;
  }
  *value = TWDR;
  return 1;
}
uint8_t rtcRead(uint8_t *data) {
  rtcErrorStatus = 0;
  rtcTimedOut = 0;
  if (!TWI_start(0xD0)) {
    TWI_stop();
    return 0;
  }
  if (!TWI_write(0x00)) {
    TWI_stop();
    return 0;
  }
  if (!TWI_start(0xD1)) {
    TWI_stop();
    return 0;
  }
  for (uint8_t i = 0; i < 6; i++) {
    if (!TWI_readACK(&data[i])) {
      TWI_stop();
      return 0;
    }
  }
  if (!TWI_readNACK(&data[6])) {
    TWI_stop();
    return 0;
  }
  TWI_stop();
  return 1;
}
uint8_t toBCD(uint8_t value) {
  return ((value / 10) << 4) | (value % 10);
}

uint8_t rtcSetTime(uint16_t year, uint8_t month, uint8_t day,
                   uint8_t hour, uint8_t minute, uint8_t second) {
  rtcErrorStatus = 0;
  rtcTimedOut = 0;

  if (year < 2000 || year > 2099 || month < 1 || month > 12 ||
      hour > 23 || minute > 59 || second > 59) return 0;

  uint8_t daysInMonth[] = {31, 28, 31, 30, 31, 30,
                           31, 31, 30, 31, 30, 31};
  uint8_t leapYear = ((year % 4) == 0);
  if (leapYear) daysInMonth[1] = 29;
  if (day < 1 || day > daysInMonth[month - 1]) return 0;

  if (!TWI_start(0xD0)) { TWI_stop(); return 0; }
  if (!TWI_write(0x00)) { TWI_stop(); return 0; }

  if (!TWI_write(toBCD(second))) { TWI_stop(); return 0; }
  if (!TWI_write(toBCD(minute))) { TWI_stop(); return 0; }
  if (!TWI_write(toBCD(hour))) { TWI_stop(); return 0; }
  if (!TWI_write(0x01)) { TWI_stop(); return 0; } 
  if (!TWI_write(toBCD(day))) { TWI_stop(); return 0; }
  if (!TWI_write(toBCD(month))) { TWI_stop(); return 0; }
  if (!TWI_write(toBCD((uint8_t)(year - 2000)))) { TWI_stop(); return 0; }

  TWI_stop();
  return 1;
}

char rtcCommandBuffer[24];
uint8_t rtcCommandLength = 0;

uint8_t twoDigits(const char *text) {
  return (uint8_t)((text[0] - '0') * 10 + (text[1] - '0'));
}

void processRTCCommand() {

  if (rtcCommandLength != 23 ||
      rtcCommandBuffer[0] != 'S' || rtcCommandBuffer[1] != 'E' ||
      rtcCommandBuffer[2] != 'T' || rtcCommandBuffer[3] != ' ' ||
      rtcCommandBuffer[8] != '-' || rtcCommandBuffer[11] != '-' ||
      rtcCommandBuffer[14] != ' ' || rtcCommandBuffer[17] != ':' ||
      rtcCommandBuffer[20] != ':') {
    UART_sendString("Invalid command. Use: SET YYYY-MM-DD HH:MM:SS\r\n");
    return;
  }

  for (uint8_t i = 4; i < 23; i++) {
    if (i == 8 || i == 11 || i == 14 || i == 17 || i == 20) continue;
    if (rtcCommandBuffer[i] < '0' || rtcCommandBuffer[i] > '9') {
      UART_sendString("Invalid date/time digits.\r\n");
      return;
    }
  }

  uint16_t year = (uint16_t)(rtcCommandBuffer[4] - '0') * 1000 +
                  (uint16_t)(rtcCommandBuffer[5] - '0') * 100 +
                  (uint16_t)(rtcCommandBuffer[6] - '0') * 10 +
                  (uint16_t)(rtcCommandBuffer[7] - '0');
  uint8_t month = twoDigits(&rtcCommandBuffer[9]);
  uint8_t day = twoDigits(&rtcCommandBuffer[12]);
  uint8_t hour = twoDigits(&rtcCommandBuffer[15]);
  uint8_t minute = twoDigits(&rtcCommandBuffer[18]);
  uint8_t second = twoDigits(&rtcCommandBuffer[21]);

  if (rtcSetTime(year, month, day, hour, minute, second)) {
    UART_sendString("RTC synchronized to ");
    UART_sendNumber(year);
    UART_sendChar('-');
    if (month < 10) UART_sendChar('0');
    UART_sendNumber(month);
    UART_sendChar('-');
    if (day < 10) UART_sendChar('0');
    UART_sendNumber(day);
    UART_sendChar(' ');
    if (hour < 10) UART_sendChar('0');
    UART_sendNumber(hour);
    UART_sendChar(':');
    if (minute < 10) UART_sendChar('0');
    UART_sendNumber(minute);
    UART_sendChar(':');
    if (second < 10) UART_sendChar('0');
    UART_sendNumber(second);
    UART_sendString("\r\n");
  } else {
    UART_sendString("RTC setting failed; check date/time and I2C connection.\r\n");
  }
}

void UART_checkRTCCommand() {
  while (UCSR0A & (1 << RXC0)) {
    char received = UDR0;
    if (received == '\r') continue;
    if (received == '\n') {
      rtcCommandBuffer[rtcCommandLength] = 0;
      processRTCCommand();
      rtcCommandLength = 0;
    } else if (rtcCommandLength < sizeof(rtcCommandBuffer) - 1) {
      rtcCommandBuffer[rtcCommandLength++] = received;
    } else {
      rtcCommandLength = 0;
      UART_sendString("Command too long.\r\n");
    }
  }
}

uint8_t fromBCD(uint8_t value) {
  return ((value >> 4) * 10) + (value & 0x0F);
}
void logTimestamp() {
  uint8_t t[7];
  if (!rtcRead(t)) {
    const char hexDigits[] = "0123456789ABCDEF";
    UART_sendString("RTC unavailable (");
    if (rtcTimedOut) UART_sendString("TWI timeout; ");
    UART_sendString("TWSR=0x");
    UART_sendChar(hexDigits[(rtcErrorStatus >> 4) & 0x0F]);
    UART_sendChar(hexDigits[rtcErrorStatus & 0x0F]);
    UART_sendString(", TWCR=0x");
    UART_sendChar(hexDigits[(TWCR >> 4) & 0x0F]);
    UART_sendChar(hexDigits[TWCR & 0x0F]);
    UART_sendString(", SDA/SCL=");
    UART_sendChar((PIND & (1 << PD1)) ? '1' : '0');
    UART_sendChar('/');
    UART_sendChar((PIND & (1 << PD0)) ? '1' : '0');
    UART_sendChar(')');
    return;
  }
  UART_sendString("20"); UART_sendNumber(fromBCD(t[6])); UART_sendChar('-');
  UART_sendNumber(fromBCD(t[5] & 0x1F)); UART_sendChar('-'); UART_sendNumber(fromBCD(t[4] & 0x3F)); UART_sendChar(' ');
  UART_sendNumber(fromBCD(t[2] & 0x3F)); UART_sendChar(':');
  UART_sendNumber(fromBCD(t[1] & 0x7F)); UART_sendChar(':');
  UART_sendNumber(fromBCD(t[0] & 0x7F));
}
void logEvent(const char *message) {
  UART_sendString("\r\n");
  logTimestamp();
  UART_sendString(" | ");
  UART_sendString(message);
  UART_sendString("\r\n");
}
void logDistance() {
  UART_sendString("\r\n");
  logTimestamp();
  UART_sendString(" | Distance: ");
  UART_sendNumber(distanceCM);
  UART_sendString(" cm\r\n");
}
void ADC_init() {
  ADMUX = (1 << REFS0);
  ADCSRA = (1 << ADEN) |
           (1 << ADPS2) |
           (1 << ADPS1) |
           (1 << ADPS0);
}
uint16_t ADC_read(uint8_t channel) {
  ADMUX = (1 << REFS0) | (channel & 0x07);
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC));
  return ADC;
}
void LCD_pulse() {
  PORTG |= (1 << PG0);
  waitMicroseconds(1);
  PORTG &= ~(1 << PG0);
  waitMicroseconds(60);
}
void LCD_sendNibble(uint8_t value) {
  PORTL &= 0x0F;
  PORTL |= ((value & 0x01) << 7) |
           ((value & 0x02) << 5) |
           ((value & 0x04) << 3) |
           ((value & 0x08) << 1);
  LCD_pulse();
}
void LCD_command(uint8_t command) {
  PORTG &= ~(1 << PG1);
  LCD_sendNibble(command >> 4);
  LCD_sendNibble(command);
}
void LCD_data(uint8_t data) {
  PORTG |= (1 << PG1);
  LCD_sendNibble(data >> 4);
  LCD_sendNibble(data);
}
void LCD_init() {

  waitMilliseconds(50);
  PORTG &= ~((1 << PG1) | (1 << PG0));

  LCD_sendNibble(0x03);
  waitMilliseconds(5);
  LCD_sendNibble(0x03);
  waitMicroseconds(200);
  LCD_sendNibble(0x03);
  waitMicroseconds(200);
  LCD_sendNibble(0x02);
  waitMicroseconds(200);

  LCD_command(0x28);  
  waitMicroseconds(100);
  LCD_command(0x08); 
  waitMicroseconds(100);
  LCD_command(0x01); 
  waitMilliseconds(3);
  LCD_command(0x06); 
  waitMicroseconds(100);
  LCD_command(0x0C); 
  waitMicroseconds(100);
}
void LCD_clear() {
  LCD_command(0x01);
  waitMilliseconds(3);
}
void LCD_line(uint8_t line, const char *message) {
  LCD_command(line == 0 ? 0x80 : 0xC0);
  for (uint8_t count = 0; count < 16; count++) {
    if (message && *message) {
      LCD_data((uint8_t)*message++);
    } else {
      LCD_data(' ');
    }
  }
}
void LCD_showDistance(uint16_t value) {
  char line[17] = "Distance: ";
  char digits[5];
  uint8_t count = 0;
  do {
    digits[count++] = '0' + value % 10;
    value /= 10;
  } while (value && count < 5);

  uint8_t pos = 10;
  while (count && pos < 13) {
    line[pos++] = digits[--count];
  }
  if (pos < 16) line[pos++] = ' ';
  if (pos < 16) line[pos++] = 'c';
  if (pos < 16) line[pos++] = 'm';
  line[pos] = 0;
  LCD_line(1, line);
}
void RGB1_off() {
 
  TCCR2A &= ~((1 << COM2A1) | (1 << COM2A0) |
              (1 << COM2B1) | (1 << COM2B0));
  PORTH &= ~(1 << PH6); 
  PORTB &= ~((1 << PB4) | (1 << PB5));  
  OCR2A = 0;
  OCR2B = 0;
}
void LEDs_off() {
  PORTC &= ~((1 << RED_LED) |
             (1 << YELLOW_LED) |
             (1 << BLUE_LED) |
             (1 << WHITE_LED) |
             (1 << GREEN_LED));
  PORTH &= ~((1 << PH4) | (1 << PH5));
  PORTB &= ~(1 << PB6);  
  RGB1_off();
}
void RGB1_orange() {
  OCR2B = 255;
  OCR2A = 65;
  TCCR2A = (TCCR2A & ~((1 << COM2A0) | (1 << COM2B0))) |
           (1 << COM2A1) | (1 << COM2B1);
  PORTB &= ~(1 << PB5);  
}
void RGB2_purple() {
  DDRH |= (1 << PH4) | (1 << PH5);
  DDRB |= (1 << PB6);
  PORTH |= (1 << PH4);
  PORTH &= ~(1 << PH5);
  PORTB |= (1 << PB6);
}
void updateLEDs() {
  LEDs_off();
  switch (currentState) {
    case OFF:
      PORTC |= (1 << RED_LED);
      break;
    case IDLE:
      PORTC |= (1 << YELLOW_LED);
      break;
    case SCANNING:
    
      DDRC |= (1 << GREEN_LED);
      PORTC |= (1 << GREEN_LED);
      RGB2_purple();
      break;
    case MANUAL:
      RGB1_orange();
      break;
    case ACTIVE:
      PORTC |= (1 << WHITE_LED);
      break;
    case ERROR_STATE:
      PORTC |= (1 << BLUE_LED);
      break;
  }
}
uint16_t measureDistance() {
  sensorFault = 0;
  TCNT4 = 0;
  while (PINA & (1 << ECHO_PIN)) {
    if (TCNT4 >= 60000) {
      sensorFault = 1;
      return 0;
    }
  }
  PORTA &= ~(1 << TRIG_PIN);
  waitMicroseconds(2);
  PORTA |= (1 << TRIG_PIN);
  waitMicroseconds(10);
  PORTA &= ~(1 << TRIG_PIN);
  TCNT4 = 0;
  while (!(PINA & (1 << ECHO_PIN))) {
    if (TCNT4 >= 60000) return 0;
  }
  TCNT4 = 0;
  while (PINA & (1 << ECHO_PIN)) {
    if (TCNT4 >= 50000) {
      sensorFault = 1;
      return 0;
    }
  }
  return TCNT4 / 116;
}
void updateButton(Button *button, uint8_t reading) {
  if (reading != button->previousReading) {
    button->counter = 0;
    button->previousReading = reading;
  } else if (button->counter < 4) {
    button->counter++;
  }
  if (button->counter >= 4 && reading != button->stableState) {
    button->stableState = reading;
    if (button->stableState == 0) {
      button->pressed = 1;
    }
  }
}
void readButtons(uint32_t now) {
  if (now - lastButtonSample < 5) return;
  lastButtonSample = now;
  updateButton(&offButton, (PINA & (1 << OFF_BUTTON)) ? 1 : 0);
  updateButton(&resetButton, (PINA & (1 << RESET_BUTTON)) ? 1 : 0);
  updateButton(&manualButton, (PINA & (1 << MANUAL_BUTTON)) ? 1 : 0);
}
void changeState(SystemState newState) {
  if (currentState == newState) {
    if (newState == OFF) {
      stopServo();
      updateLEDs();
      LCD_line(0, "SYSTEM OFF");
      LCD_line(1, "Press ON");
    }
    return;
  }
  currentState = newState;
  updateLEDs();
  switch (currentState) {
    case OFF:
      objectDetected = 0;
      clearReadings = 0;
      servoAngle = 180;
      scanDirection = -1;
      stopServo();
      LCD_line(0, "SYSTEM OFF");
      LCD_line(1, "Press ON");
      logEvent("System OFF");
      break;
    case IDLE:
      logEvent("System IDLE");
      stopServo();
      idleStart = millisRegister();
      LCD_clear();
      LCD_line(0, "SYSTEM IDLE");
      LCD_line(1, "Initializing");
      break;
    case SCANNING:
      if (servoAngle >= 180) scanDirection = -1;
      else if (servoAngle <= 0) scanDirection = 1;
      lastScanStep = millisRegister();
      lastLCDUpdate = millisRegister(); lastLogUpdate = lastLCDUpdate;
      logEvent("Automatic scanning");
      startServo();
      LCD_clear();
      LCD_line(0, "SCANNING");
      break;
    case MANUAL:
      lastLCDUpdate = millisRegister(); lastLogUpdate = lastLCDUpdate;
      logEvent("Manual mode");
      startServo();
      LCD_clear();
      LCD_line(0, "MANUAL MODE");
      break;
    case ACTIVE:
      lastLCDUpdate = millisRegister(); lastLogUpdate = lastLCDUpdate;
      logEvent("OBJECT DETECTED");
      stopServo();
      LCD_clear();
      LCD_line(0, "OBJECT DETECTED");
      LCD_showDistance(detectedDistanceCM);
      break;
    case ERROR_STATE:
      logEvent("SENSOR ERROR");
      stopServo();
      LCD_clear();
      LCD_line(0, "SENSOR ERROR");
      LCD_line(1, "Press RESET");
      break;
  }
}
void initializeHardware() {
  cli();
  DDRE &= ~(1 << PE4);
  PORTE |= (1 << PE4);
  DDRA &= ~((1 << OFF_BUTTON) |
            (1 << RESET_BUTTON) |
            (1 << MANUAL_BUTTON));
  PORTA |= (1 << OFF_BUTTON) |
           (1 << RESET_BUTTON) |
           (1 << MANUAL_BUTTON);
  DDRA |= (1 << TRIG_PIN);
  DDRA &= ~(1 << ECHO_PIN);
  DDRC |= (1 << RED_LED) |
          (1 << YELLOW_LED) |
          (1 << BLUE_LED) |
          (1 << WHITE_LED) |
          (1 << GREEN_LED);
  DDRH |= (1 << PH3) | (1 << PH4) |
          (1 << PH5) | (1 << PH6);
  DDRB |= (1 << PB4) | (1 << PB5) | (1 << PB6);

  TCCR2A = (1 << COM2A1) | (1 << COM2B1) |
           (1 << WGM21) | (1 << WGM20);
  TCCR2B = (1 << CS22);  
  OCR2A = 0;
  OCR2B = 0;
  DDRG |= (1 << PG0) | (1 << PG1);
  DDRL |= (1 << PL4) | (1 << PL5) |
          (1 << PL6) | (1 << PL7);
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11);
  OCR1A = 39999;
  OCR1B = 3000;
  PORTH &= ~(1 << SERVO_PIN);
  TCCR4A = 0;
  TCCR4B = (1 << CS41);
  TCNT4 = 0;
  TCCR3A = 0;
  TCCR3B = (1 << WGM32) |
           (1 << CS31) |
           (1 << CS30);
  OCR3A = 249;
  TIMSK3 |= (1 << OCIE3A);
  EICRB |= (1 << ISC41);
  EICRB &= ~(1 << ISC40);
  EIFR |= (1 << INTF4);
  EIMSK |= (1 << INT4);
  TIFR1 = (1 << OCF1A) | (1 << OCF1B);
  TIFR3 = (1 << OCF3A);
  LEDs_off();
  offButton.pressed = 0;
  resetButton.pressed = 0;
  manualButton.pressed = 0;
  onPressed = 0;
  stopServo();
  UART_init();
  TWI_init();
  ADC_init();
  sei();
  LCD_init();
  currentState = (SystemState)255;
  changeState(OFF);
  updateLEDs();
}
void setup() {
  initializeHardware();
  UART_sendString("\r\nRadar System Ready\r\n");
  UART_sendString("To set RTC, send: SET YYYY-MM-DD HH:MM:SS\r\n");
  UART_sendString("Use your current local date/time in 24-hour format.\r\n");
}
void loop() {
    UART_checkRTCCommand();
    uint32_t now = millisRegister();
    readButtons(now);
    if (offButton.pressed) {
      offButton.pressed = 0;
      resetButton.pressed = 0;
      manualButton.pressed = 0;
      uint8_t oldSREG = SREG;
      cli();
      onPressed = 0;
      SREG = oldSREG;
      sensorFault = 0;
      consecutiveSensorFaults = 0;
      resetWaitingForOn = 0;
      detectedDistanceCM = 0;
      objectDetected = 0;
      clearReadings = 0;
      changeState(OFF);
      return;
    }
    if (resetButton.pressed) {
      resetButton.pressed = 0;
      if (currentState != OFF) {
        resetWaitingForOn = 1;
        sensorFault = 0;
        consecutiveSensorFaults = 0;
        objectDetected = 0;
        clearReadings = 0;
        distanceCM = 0;
        detectedDistanceCM = 0;
        activeStart = 0;
        previousOperatingState = SCANNING;
        servoAngle = 180;
        scanDirection = -1;
        stopServo();
        setServoAngle(180);
        sensorInhibitUntil = now + 1500;
        lastSensorRead = now;
        lastScanStep = now;
        logEvent("System RESET");
        changeState(IDLE);
        idleStart = now;
        LCD_line(0, "SYSTEM RESET");
        LCD_line(1, "Starting at 180");
      }
    }
    if (onPressed) {
      uint8_t oldSREG = SREG;
      cli();
      onPressed = 0;
      SREG = oldSREG;
      if (currentState == OFF) {
        changeState(IDLE);
      } else if (currentState == IDLE && resetWaitingForOn) {
        resetWaitingForOn = 0;
        idleStart = now;
        LCD_line(0, "SYSTEM IDLE");
        LCD_line(1, "Initializing");
      }
    }
    if (manualButton.pressed) {
      manualButton.pressed = 0;
      if (currentState == SCANNING) {
        changeState(MANUAL);
      } else if (currentState == MANUAL) {
        changeState(SCANNING);
      } else if (currentState == ACTIVE) {
        previousOperatingState =
          (previousOperatingState == SCANNING) ? MANUAL : SCANNING;
      }
    }
    if (currentState == IDLE && !resetWaitingForOn) {
      if (now - idleStart >= 1000) {
        changeState(SCANNING);
      }
    }
    if (currentState == SCANNING &&
        now - lastScanStep >= 40) {
      lastScanStep = now;
      if (scanDirection > 0) {
        if (servoAngle >= 180) {
          scanDirection = -1;
        } else {
          setServoAngle(servoAngle + 2);
        }
      } else {
        if (servoAngle <= 0) {
          scanDirection = 1;
        } else {
          setServoAngle(servoAngle - 2);
        }
      }
    }
    if (currentState == MANUAL) {
      uint16_t joystickValue = ADC_read(0);
      uint8_t angle =
        (uint32_t)joystickValue * 180 / 1023;
      setServoAngle(angle);
    }
    if ((currentState == SCANNING ||
         currentState == MANUAL ||
         currentState == ACTIVE) &&
         now - lastSensorRead >= 100 &&
         (int32_t)(now - sensorInhibitUntil) >= 0) {
      lastSensorRead = now;
      distanceCM = measureDistance();
      if (sensorFault) {
        if (consecutiveSensorFaults < SENSOR_FAULT_LIMIT) {
          consecutiveSensorFaults++;
        }
        if (consecutiveSensorFaults >= SENSOR_FAULT_LIMIT) {
          changeState(ERROR_STATE);
        }
      } else {
        consecutiveSensorFaults = 0;
        if (distanceCM > 0 &&
            distanceCM <= DETECTION_DISTANCE) {
          if (currentState == SCANNING ||
              currentState == MANUAL) {
            previousOperatingState = currentState;
            activeStart = now;
            detectedDistanceCM = distanceCM;
            objectDetected = 1;
            clearReadings = 0;
            changeState(ACTIVE);
          }
        } else if (currentState == ACTIVE) {
          if (now - activeStart >= 1000 &&
              (distanceCM == 0 || distanceCM > CLEAR_DISTANCE)) {
            clearReadings++;
            if (clearReadings >= 3) {
              objectDetected = 0;
              clearReadings = 0;
              changeState(previousOperatingState);
            }
          } else {
            clearReadings = 0;
          }
        }
      }
    }
    if ((currentState == SCANNING ||
         currentState == MANUAL) &&
         now - lastLCDUpdate >= 500) {
      lastLCDUpdate = now;
      char line[17] = "Distance: ";
      char digits[5];
      uint8_t count = 0;
      uint16_t value = distanceCM;
      do {
        digits[count++] = '0' + value % 10;
        value /= 10;
      } while (value && count < 5);
      uint8_t pos = 10;
      while (count && pos < 13) line[pos++] = digits[--count];
      if (pos < 16) line[pos++] = ' ';
      if (pos < 16) line[pos++] = 'c';
      if (pos < 16) line[pos++] = 'm';
      line[pos] = 0;
      LCD_line(1, line);
    }
    if (currentState == SCANNING) {
      DDRC |= (1 << GREEN_LED);
      PORTC |= (1 << GREEN_LED);
    }
    if (currentState == OFF) {
      stopServo();
      updateLEDs();
    }
    if ((currentState == SCANNING ||
         currentState == MANUAL ||
         currentState == ACTIVE) &&
         now - lastLogUpdate >= 1000) {
      lastLogUpdate = now;
      logDistance();
    }
}
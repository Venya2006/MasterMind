/*
 * MasterMind implementation: template; see comments below on which parts need to be completed
 * CW spec: https://www.macs.hw.ac.uk/~hwloidl/Courses/F28HS/F28HS_CW2_2022.pdf
 * This repo: https://gitlab-student.macs.hw.ac.uk/f28hs-2021-22/f28hs-2021-22-staff/f28hs-2021-22-cwk2-sys

 * Compile: 
 gcc -o master-mind master-mind.c
 * Run:     
 sudo ./master-mind

 ***********************************************************************
 * The Low-level interface to LED, button, and LCD is based on:
 * wiringPi libraries by
 * Copyright (c) 2012-2013 Gordon Henderson.
 ***********************************************************************
 * See:
 *	https://projects.drogon.net/raspberry-pi/wiringpi/
 *
 *    wiringPi is free software: you can redistribute it and/or modify
 *    it under the terms of the GNU Lesser General Public License as published by
 *    the Free Software Foundation, either version 3 of the License, or
 *    (at your option) any later version.
 *
 *    wiringPi is distributed in the hope that it will be useful,
 *    but WITHOUT ANY WARRANTY; without even the implied warranty of
 *    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *    GNU Lesser General Public License for more details.
 *
 *    You should have received a copy of the GNU Lesser General Public License
 *    along with wiringPi.  If not, see <http://www.gnu.org/licenses/>.
 ***********************************************************************
*/


/* ======================================================= */
/* SECTION: includes                                       */
/* ------------------------------------------------------- */

// Include standard C libraries 

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdarg.h>

#include <unistd.h>
#include <string.h>
#include <time.h>

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sys/time.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <sys/ioctl.h>

#include <signal.h>


/* --------------------------------------------------------------------------- */
/* Config settings */
/* you can use CPP flags to e.g. print extra debugging messages */
/* or switch between different versions of the code e.g. digitalWrite() in Assembler */
#define DEBUG
#undef ASM_CODE

// =======================================================
// Tunables
// PINs (based on BCM numbering)
// For wiring see CW spec: https://www.macs.hw.ac.uk/~hwloidl/Courses/F28HS/F28HS_CW2_2022.pdf
// GPIO pin for green LED
#define LED 26
// GPIO pin for red LED
#define LED2 5
// GPIO pin for button
#define BUTTON 19
// =======================================================
// delay for loop iterations (mainly), in ms
// in mili-seconds: 0.2s
#define DELAY   200
// in micro-seconds: 3s
#define TIMEOUT 3000000
// =======================================================
// APP constants   ---------------------------------
// number of colours and length of the sequence
#define COLS 3
#define SEQL 3
// =======================================================

// generic constants

#ifndef	TRUE
#  define	TRUE	(1==1)
#  define	FALSE	(1==2)
#endif

#define	PAGE_SIZE		(4*1024)
#define	BLOCK_SIZE		(4*1024)

#define	INPUT			 0
#define	OUTPUT			 1

#define	LOW			 0
#define	HIGH			 1


// =======================================================
// Wiring (see inlined initialisation routine)

#define STRB_PIN 24
#define RS_PIN   25
#define DATA0_PIN 23
#define DATA1_PIN 10
#define DATA2_PIN 27
#define DATA3_PIN 22

/* ======================================================= */
/* SECTION: constants and prototypes                       */
/* ------------------------------------------------------- */

// =======================================================
// char data for the CGRAM, i.e. defining new characters for the display

static unsigned char newChar [8] = 
{
  0b11111,
  0b10001,
  0b10001,
  0b10101,
  0b11111,
  0b10001,
  0b10001,
  0b11111,
} ;

/* Constants */

static const int colors = COLS;
static const int seqlen = SEQL;

static char* color_names[] = { "red", "green", "blue" };

static int* theSeq = NULL;

static int *seq1, *seq2, *cpy1, *cpy2;

/* --------------------------------------------------------------------------- */

// data structure holding data on the representation of the LCD
struct lcdDataStruct
{
  int bits, rows, cols ;
  int rsPin, strbPin ;
  int dataPins [8] ;
  int cx, cy ;
} ;

static int lcdControl ;

/* ***************************************************************************** */
/* INLINED fcts from wiringPi/devLib/lcd.c: */
// HD44780U Commands (see Fig 11, p28 of the Hitachi HD44780U datasheet)

#define	LCD_CLEAR	0x01
#define	LCD_HOME	0x02
#define	LCD_ENTRY	0x04
#define	LCD_CTRL	0x08
#define	LCD_CDSHIFT	0x10
#define	LCD_FUNC	0x20
#define	LCD_CGRAM	0x40
#define	LCD_DGRAM	0x80

// Bits in the entry register

#define	LCD_ENTRY_SH		0x01
#define	LCD_ENTRY_ID		0x02

// Bits in the control register

#define	LCD_BLINK_CTRL		0x01
#define	LCD_CURSOR_CTRL		0x02
#define	LCD_DISPLAY_CTRL	0x04

// Bits in the function register

#define	LCD_FUNC_F	0x04
#define	LCD_FUNC_N	0x08
#define	LCD_FUNC_DL	0x10

#define	LCD_CDSHIFT_RL	0x04

// Mask for the bottom 64 pins which belong to the Raspberry Pi
//	The others are available for the other devices

#define	PI_GPIO_MASK	(0xFFFFFFC0)

static unsigned int gpiobase ;
static uint32_t *gpio ;

static int timed_out = 0;

/* ------------------------------------------------------- */
// misc prototypes

int failure (int fatal, const char *message, ...);
void waitForEnter (void);
int waitForButton (uint32_t *gpio, int button);

/* ======================================================= */
/* SECTION: hardware interface (LED, button, LCD display)  */
/* ------------------------------------------------------- */
/* low-level interface to the hardware */


void delay(unsigned int howLong);

/* These are just prototypes; you need to complete the code for each function */

/* send a @value@ (LOW or HIGH) on pin number @pin@; @gpio@ is the mmaped GPIO base address */
void digitalWrite (uint32_t *gpio, int pin, int value){
  int reg = (value) ? (7) : (10);
int shift = pin % 32;

asm volatile(
    "mov r1, %1 \n"
    "mov r2, #1 \n"
    "lsl r2, r2, r1 \n"
    "str r2, [%0] \n"
    :
    :"r" (&gpio[reg]), "r" (shift)
    :"r1", "r2" , "memory"
);
}

/* set the @mode@ of a GPIO @pin@ to INPUT or OUTPUT; @gpio@ is the mmaped GPIO base address */
void pinMode(uint32_t *gpio, int pin, int mode){
  int reg = pin / 10;
  int shift = (pin % 10) * 3;

  asm volatile (
      "ldr r1, [%0]      \n"
      "bic r1, r1, %1    \n"
      "orr r1, r1, %2    \n"
      "str r1, [%0]      \n"
      :
      : "r" (&gpio[reg]), "r" (7 << shift), "r" (mode << shift)
      : "r1", "memory"
  );
}
/* send a @value@ (LOW or HIGH) on pin number @pin@; @gpio@ is the mmaped GPIO base address */
/* can use digitalWrite(), depending on your implementation */
void writeLED(uint32_t *gpio, int led, int value){
  asm volatile (
    "mov r3, #1     \n"

    "mov r0, %0     \n"
    "mov r1, %1     \n"
    "mov r2, r3     \n"
    "bl pinMode     \n"

    "mov r0, %0     \n"
    "mov r1, %1     \n"
    "mov r2, %2     \n"
    "bl digitalWrite\n"

    "bx lr          \n"
    :
    : "r" (gpio), "r" (led), "r" (value)
    : "r0", "r1", "r2", "r3", "memory"
);
}

/* read a @value@ (LOW or HIGH) from pin number @pin@ (a button device); @gpio@ is the mmaped GPIO base address */
int readButton(uint32_t *gpio, int button){
  int shift = button % 32;
  int result;

  asm volatile (
      "ldr r1, [%1, #0x34] \n"  // Load GPIO_LEV0 register (0x34 offset)
      "mov r2, #1          \n"
      "lsl r2, r2, %2      \n"  // Shift 1 by 'shift' positions
      "and r1, r1, r2      \n"  // Mask the relevant bit
      "cmp r1, #0          \n"  // Compare result with 0
      "movne %0, #1        \n"  // If not zero, result = 1
      "moveq %0, #0        \n"  // If zero, result = 0
      : "=r" (result)
      : "r" (gpio), "r" (shift)
      : "r1", "r2", "memory"
  );

  return result;
}

/* wait for a button input on pin number @button@; @gpio@ is the mmaped GPIO base address */
int waitForButton (uint32_t *gpio, int button){
  while (!readButton(gpio, button));
  while (readButton(gpio, button));
}


void lcdClear(struct lcdDataStruct *lcd);
void lcdPosition(struct lcdDataStruct *lcd, int x, int y);
void lcdPuts(struct lcdDataStruct *lcd, const char *string);
void blinkN(uint32_t *gpio, int led, int c);



/* ======================================================= */
/* SECTION: game logic                                     */
/* ------------------------------------------------------- */
/* AUX fcts of the game logic */

/*
 * Initializes the secret sequence with random values.
 * The sequence will have SEQL numbers, each between 1 and COLS.
 */
void initSeq() {
  
    srand(time(NULL)); 

    if (theSeq == NULL) {
        theSeq = (int*) malloc(SEQL * sizeof(int));
        if (theSeq == NULL) {
            fprintf(stderr, "Memory allocation failed!\n");
            exit(1);
        }
    }
  
    for (int i = 0; i < SEQL; i++) {
        theSeq[i] = (rand() % COLS)+1; 
    }
  
  
}

/* display the sequence on the terminal window, using the format from the sample run in the spec */
void showSeq(int *seq) {
    printf("Secret : ");
    for (int i = 0; i < SEQL; i++) {
        printf("%d ", seq[i]);
    }
    printf("\n");
}

#define NAN1 8
#define NAN2 9

/**
 * Compares two sequences and counts:
 * - exact matches (correct number in correct position)
 * - approximate matches (correct number in wrong position)
 *
 * Returns:
 *   A pointer:
 *     [0] => number of exact matches
 *     [1] => number of approximate matches
 *
 */

int* countMatches(int *seq1, int *seq2) {
        int *result = (int*) malloc(2 * sizeof(int));  // Allocate memory for 2 values
      if (result == NULL) {
          fprintf(stderr, "Memory allocation failed!\n");
          exit(1);
      }

      int exact = 0, contained = 0;
      int occupiedSeq1[SEQL] = {0};  // Track occupied elements in seq1
      int occupiedSeq2[SEQL] = {0};  // Track occupied elements in seq2

      asm volatile (
        "mov r0 ,#0 \n" //exact
        "mov r1 ,#0 \n" //contained

        "mov r2 ,#0 \n" // i
        "loop_f1: \n" //for loop starts
        "cmp r2, %4 \n" //checks if i if greater than SEQL
        "bge end_loopf1 \n" //if greater ends the loop

        "ldr r3, [%2,r2,lsl #2] \n" //seq1
        "ldr r4, [%3,r2,lsl #2] \n" //seq2
        "cmp r3, r4 \n" //compares seq1 and seq2

        "bne continue_f1 \n" // if yes

        "add r0, r0 ,#1 \n" //increment exact by 1
        "mov r3, #1 \n" // 1 in r3
        "str r3,[%0, r2, lsl#2] \n" //occupiedSeq1[i]
        "str r3,[%1, r2, lsl#2] \n"//occupiedSeq2[i]

        "continue_f1: \n"
        "add r2, r2 ,#1 \n" //increase value of i by one
        "b loop_f1 \n"

        "end_loopf1: \n"


         // Step 2: Count approximate matches

         "mov r2 ,#0 \n" // i
         "loop_f3: \n" //for loop starts
         "cmp r2, %4 \n" //checks if i if greater than SEQL
         "bge end_loopf3 \n" //if greater ends the loop

         "ldr r3, [%1,r2,lsl #2] \n" //occupiedSeq2[i]
         "cmp r3,#1 \n" //check if true
         "beq continue_f3 \n" //if not continue with loop

         "mov r4,#0 \n" //j
         "loop_f4: \n"//for loop starts
         "cmp r4, %4 \n"  //checks if j is greater than SEQL
         "bge end_loopf4  \n" //if greater ends the loop

         "ldr r3, [%0,r4,lsl #2] \n"  //occupiedSeq1[i]

         "ldr r5, [%2,r4,lsl #2] \n"// seq1[j]
         "cmp r3, #1 \n" //check if true
         "beq continue_f4 \n" //if not continue

         "ldr r3, [%3,r2,lsl #2] \n" //seq2[i]
         "cmp r3,r5 \n" //check if same
         "bne continue_f4 \n" //if yes continue

         "add r1,r1,#1 \n"//increment vale of contained by 1
         "mov r3,#1 \n" //r3 value is 1
         "str r3,[%0,r4,lsl #2] \n" //occupiedSeq1[j] = 1
         "b end_loopf4 \n"

         "continue_f4: \n"//inner loop
         "add r4, r4 ,#1 \n"//increment value of j by 1
         "b loop_f4 \n"
         "end_loopf4: \n" //close loop

         "continue_f3: \n"//outer loop
         "add r2, r2 ,#1 \n" //increment value of i by 1
         "b loop_f3 \n"
         "end_loopf3: \n" //close looop


        "str r0, [%5] \n"  //exact stored
        "str r1, [%5, #4] \n" //contained stored

        :
        : "r" (occupiedSeq1), "r" (occupiedSeq2) , "r" (seq1), "r" (seq2) , "r" (SEQL), "r" (result)
        : "r0", "r1", "r2", "r3", "r4", "r5", "memory"
      );

      return result;
  }

/* Shows the results from calling countMatches on seq1 and seq1 */
void showMatches(int* /* or int* */ code, /* only for debugging */ int *seq1, int *seq2, /* optional, to control layout */ int lcd_format) {
    
  int exact = code[0];
  int contained = code[1]; 
  printf("\n");
  printf("Exact : %d",exact);
  printf("\n");
  printf("Approximate : %d",contained);
  printf("\n");

}

/* Parses an integer value as a list of digits, and put them into @seq@ */
void readSeq(int *seq, int val) {
    
  if (seq == NULL)
  {
    seq = (int *)malloc(SEQL * sizeof(int));
  }

  for (int i = SEQL - 1; i >= 0; i--) {
    seq[i] = val % 10;
    val /= 10;
}
}


/* ======================================================= */
/* SECTION: TIMER code                                     */
/* ------------------------------------------------------- */
/* TIMER code */

/* timestamps needed to implement a time-out mechanism */
static uint64_t startT, stopT;


/*
 * Returns the current timestamp in microseconds
 */
uint64_t timeInMicroseconds(){
    struct timeval currentTime;
    gettimeofday(&currentTime, NULL);
    return (currentTime.tv_sec * 1000000) + currentTime.tv_usec;
}

/* This flag is used to indicate that a timeout has occurred
 */
volatile sig_atomic_t time_out = 0;


/**
 * Signal handler that is called when the timer expires.
 * It sets the `time_out` flag to indicate timeout and records the stop time.
 */
void timer_handler(int signum) {
  stopT = timeInMicroseconds();
  time_out = 1;
}


/**
 * Initializes and starts an interval timer that expires after `timeout` microseconds.
 * Sets up the signal handler to `timer_handler` for `SIGALRM`.
 * Also stores the start time for reference.
 */
void initITimer(uint64_t timeout){
  struct sigaction sa;
  struct itimerval timer;

  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = &timer_handler;
  sigaction(SIGALRM, &sa, NULL);

  timer.it_value.tv_sec = timeout / 1000000;
  timer.it_value.tv_usec = timeout % 1000000;

  timer.it_interval.tv_sec = 0;
  timer.it_interval.tv_usec = 0;

  time_out = 0;
  startT = timeInMicroseconds();

  setitimer(ITIMER_REAL, &timer, NULL);
}

/* ======================================================= */
/* SECTION: Aux function                                   */
/* ------------------------------------------------------- */
/* misc aux functions */

int failure (int fatal, const char *message, ...)
{
  va_list argp ;
  char buffer [1024] ;

  if (!fatal) //  && wiringPiReturnCodes)
    return -1 ;

  va_start (argp, message) ;
  vsnprintf (buffer, 1023, message, argp) ;
  va_end (argp) ;

  fprintf (stderr, "%s", buffer) ;
  exit (EXIT_FAILURE) ;

  return 0 ;
}

/*
 * waitForEnter:
 *********************************************************************************
 */

void waitForEnter (void)
{
  printf ("Press ENTER to continue: ") ;
  (void)fgetc (stdin) ;
}

/*
 * delay:
 *	Wait for some number of milliseconds
 *********************************************************************************
 */

void delay (unsigned int howLong)
{
  struct timespec sleeper, dummy ;

  sleeper.tv_sec  = (time_t)(howLong / 1000) ;
  sleeper.tv_nsec = (long)(howLong % 1000) * 1000000 ;

  nanosleep (&sleeper, &dummy) ;
}

/* From wiringPi code; comment by Gordon Henderson
 * delayMicroseconds:
 *	This is somewhat intersting. It seems that on the Pi, a single call
 *	to nanosleep takes some 80 to 130 microseconds anyway, so while
 *	obeying the standards (may take longer), it's not always what we
 *	want!
 *
 *	So what I'll do now is if the delay is less than 100uS we'll do it
 *	in a hard loop, watching a built-in counter on the ARM chip. This is
 *	somewhat sub-optimal in that it uses 100% CPU, something not an issue
 *	in a microcontroller, but under a multi-tasking, multi-user OS, it's
 *	wastefull, however we've no real choice )-:
 *
 *      Plan B: It seems all might not be well with that plan, so changing it
 *      to use gettimeofday () and poll on that instead...
 *********************************************************************************
 */

void delayMicroseconds (unsigned int howLong)
{
  struct timespec sleeper ;
  unsigned int uSecs = howLong % 1000000 ;
  unsigned int wSecs = howLong / 1000000 ;

  /**/ if (howLong ==   0)
    return ;
#if 0
  else if (howLong  < 100)
    delayMicrosecondsHard (howLong) ;
#endif
  else
  {
    sleeper.tv_sec  = wSecs ;
    sleeper.tv_nsec = (long)(uSecs * 1000L) ;
    nanosleep (&sleeper, NULL) ;
  }
}

/* ======================================================= */
/* SECTION: LCD functions                                  */
/* ------------------------------------------------------- */
/* medium-level interface functions (all in C) */

/* from wiringPi:
 * strobe:
 *	Toggle the strobe (Really the "E") pin to the device.
 *	According to the docs, data is latched on the falling edge.
 *********************************************************************************
 */

void strobe (const struct lcdDataStruct *lcd)
{

  // Note timing changes for new version of delayMicroseconds ()
  digitalWrite (gpio, lcd->strbPin, 1) ; delayMicroseconds (50) ;
  digitalWrite (gpio, lcd->strbPin, 0) ; delayMicroseconds (50) ;
}

/*
 * sentDataCmd:
 *	Send an data or command byte to the display.
 *********************************************************************************
 */

void sendDataCmd (const struct lcdDataStruct *lcd, unsigned char data)
{
  register unsigned char myData = data ;
  unsigned char          i, d4 ;

  if (lcd->bits == 4)
  {
    d4 = (myData >> 4) & 0x0F;
    for (i = 0 ; i < 4 ; ++i)
    {
      digitalWrite (gpio, lcd->dataPins [i], (d4 & 1)) ;
      d4 >>= 1 ;
    }
    strobe (lcd) ;

    d4 = myData & 0x0F ;
    for (i = 0 ; i < 4 ; ++i)
    {
      digitalWrite (gpio, lcd->dataPins [i], (d4 & 1)) ;
      d4 >>= 1 ;
    }
  }
  else
  {
    for (i = 0 ; i < 8 ; ++i)
    {
      digitalWrite (gpio, lcd->dataPins [i], (myData & 1)) ;
      myData >>= 1 ;
    }
  }
  strobe (lcd) ;
}

/*
 * lcdPutCommand:
 *	Send a command byte to the display
 *********************************************************************************
 */

void lcdPutCommand (const struct lcdDataStruct *lcd, unsigned char command)
{
#ifdef DEBUG
//   fprintf(stderr, "lcdPutCommand: digitalWrite(%d,%d) and sendDataCmd(%d,%d)\n", lcd->rsPin,   0, lcd, command);
#endif
  digitalWrite (gpio, lcd->rsPin,   0) ;
  sendDataCmd  (lcd, command) ;
  delay (2) ;
}

void lcdPut4Command (const struct lcdDataStruct *lcd, unsigned char command)
{
  register unsigned char myCommand = command ;
  register unsigned char i ;

  digitalWrite (gpio, lcd->rsPin,   0) ;

  for (i = 0 ; i < 4 ; ++i)
  {
    digitalWrite (gpio, lcd->dataPins [i], (myCommand & 1)) ;
    myCommand >>= 1 ;
  }
  strobe (lcd) ;
}

/*
 * lcdHome: lcdClear:
 *	Home the cursor or clear the screen.
 *********************************************************************************
 */

void lcdHome (struct lcdDataStruct *lcd)
{
#ifdef DEBUG
//   fprintf(stderr, "lcdHome: lcdPutCommand(%d,%d)\n", lcd, LCD_HOME);
#endif
  lcdPutCommand (lcd, LCD_HOME) ;
  lcd->cx = lcd->cy = 0 ;
  delay (5) ;
}

void lcdClear (struct lcdDataStruct *lcd)
{
#ifdef DEBUG
//   fprintf(stderr, "lcdClear: lcdPutCommand(%d,%d) and lcdPutCommand(%d,%d)\n", lcd, LCD_CLEAR, lcd, LCD_HOME);
#endif
  lcdPutCommand (lcd, LCD_CLEAR) ;
  lcdPutCommand (lcd, LCD_HOME) ;
  lcd->cx = lcd->cy = 0 ;
  delay (5) ;
}

/*
 * lcdPosition:
 *	Update the position of the cursor on the display.
 *	Ignore invalid locations.
 *********************************************************************************
 */

void lcdPosition (struct lcdDataStruct *lcd, int x, int y)
{
  // struct lcdDataStruct *lcd = lcds [fd] ;

  if ((x > lcd->cols) || (x < 0))
    return ;
  if ((y > lcd->rows) || (y < 0))
    return ;

  lcdPutCommand (lcd, x + (LCD_DGRAM | (y>0 ? 0x40 : 0x00)  /* rowOff [y] */  )) ;

  lcd->cx = x ;
  lcd->cy = y ;
}



/*
 * lcdDisplay: lcdCursor: lcdCursorBlink:
 *	Turn the display, cursor, cursor blinking on/off
 *********************************************************************************
 */

void lcdDisplay (struct lcdDataStruct *lcd, int state)
{
  if (state)
    lcdControl |=  LCD_DISPLAY_CTRL ;
  else
    lcdControl &= ~LCD_DISPLAY_CTRL ;

  lcdPutCommand (lcd, LCD_CTRL | lcdControl) ; 
}

void lcdCursor (struct lcdDataStruct *lcd, int state)
{
  if (state)
    lcdControl |=  LCD_CURSOR_CTRL ;
  else
    lcdControl &= ~LCD_CURSOR_CTRL ;

  lcdPutCommand (lcd, LCD_CTRL | lcdControl) ; 
}

void lcdCursorBlink (struct lcdDataStruct *lcd, int state)
{
  if (state)
    lcdControl |=  LCD_BLINK_CTRL ;
  else
    lcdControl &= ~LCD_BLINK_CTRL ;

  lcdPutCommand (lcd, LCD_CTRL | lcdControl) ; 
}

/*
 * lcdPutchar:
 *	Send a data byte to be displayed on the display. We implement a very
 *	simple terminal here - with line wrapping, but no scrolling. Yet.
 *********************************************************************************
 */

void lcdPutchar (struct lcdDataStruct *lcd, unsigned char data)
{
  digitalWrite (gpio, lcd->rsPin, 1) ;
  sendDataCmd  (lcd, data) ;

  if (++lcd->cx == lcd->cols)
  {
    lcd->cx = 0 ;
    if (++lcd->cy == lcd->rows)
      lcd->cy = 0 ;
    
    // TODO: inline computation of address and eliminate rowOff
    lcdPutCommand (lcd, lcd->cx + (LCD_DGRAM | (lcd->cy>0 ? 0x40 : 0x00)   /* rowOff [lcd->cy] */  )) ;
  }
}


/*
 * lcdPuts:
 *	Send a string to be displayed on the display
 *********************************************************************************
 */

void lcdPuts (struct lcdDataStruct *lcd, const char *string)
{
  while (*string)
    lcdPutchar (lcd, *string++) ;
}

/* ======================================================= */
/* SECTION: aux functions for game logic                   */
/* ------------------------------------------------------- */

/* ********************************************************** */
/* COMPLETE the code for all of the functions in this SECTION */
/* Implement these as C functions in this file                */
/* ********************************************************** */

/* --------------------------------------------------------------------------- */
/* interface on top of the low-level pin I/O code */

/* Blink the led on pin @led@, @c@ times */
void blinkN(uint32_t *gpio, int led, int c) {
    for (int i = 0; i < c; i++)
    {
      digitalWrite(gpio, led, HIGH);
      delay(500); 
      digitalWrite(gpio, led, LOW);
      delay(500);
    }
  }


// Function to process the name and blink LEDs based on vowels or consonants
void processName(char *name) {

    // Loop through each character of the name
    for (int i = 0; i < strlen(name); i++) {
        char ch =name[i];  


        // Check if the character is a vowel or consonant and blink accordingly
        if(ch == 'A' || ch == 'E' || ch == 'I' || ch == 'O' || ch == 'U') {
            blinkN(gpio,LED,1);  // Blink the green LED

        } else {
            blinkN(gpio,LED2,1);  // Blink the red LED
        }
    }
}

/* ======================================================= */
/* SECTION: main fct                                       */
/* ------------------------------------------------------- */

int main (int argc, char *argv[])
{ 
  struct lcdDataStruct *lcd ;
  int bits, rows, cols ;
  unsigned char func ;

  int found = 0, attempts = 0, i, j, code;
  int c, d, buttonPressed, rel, foo;
  int *attSeq;

  int pinLED = LED, pin2LED2 = LED2, pinButton = BUTTON;
  int fSel, shift, pin,  clrOff, setOff, off, res;
  int fd ;

  int  exact, contained;
  char str1[32];
  char str2[32];
  
  struct timeval t1, t2 ;
  int t ;

  char buf [32] ;

  // variables for command-line processing
  char str_in[20], str[20] = "some text";
  int verbose = 0, debug = 0, help = 0, opt_m = 0, opt_n = 0, opt_s = 0, unit_test = 0, *res_matches = 0;
  
  // -------------------------------------------------------
  // process command-line arguments

  // see: man 3 getopt for docu and an example of command line parsing
  { // see the CW spec for the intended meaning of these options
    int opt;
    while ((opt = getopt(argc, argv, "hvdus:")) != -1) {
      switch (opt) {
      case 'v':
	verbose = 1;
	break;
      case 'h':
	help = 1;
	break;
      case 'd':
	debug = 1;
	break;
      case 'u':
	unit_test = 1;
	break;
      case 's':
	opt_s = atoi(optarg); 
	break;
      default: /* '?' */
	fprintf(stderr, "Usage: %s [-h] [-v] [-d] [-u <seq1> <seq2>] [-s <secret seq>]  \n", argv[0]);
	exit(EXIT_FAILURE);
      }
    }
  }

  if (help) {
    fprintf(stderr, "MasterMind program, running on a Raspberry Pi, with connected LED, button and LCD display\n"); 
    fprintf(stderr, "Use the button for input of numbers. The LCD display will show the matches with the secret sequence.\n"); 
    fprintf(stderr, "For full specification of the program see: https://www.macs.hw.ac.uk/~hwloidl/Courses/F28HS/F28HS_CW2_2022.pdf\n"); 
    fprintf(stderr, "Usage: %s [-h] [-v] [-d] [-u <seq1> <seq2>] [-s <secret seq>]  \n", argv[0]);
    exit(EXIT_SUCCESS);
  }
  
  if (unit_test && optind >= argc-1) {
    fprintf(stderr, "Expected 2 arguments after option -u\n");
    exit(EXIT_FAILURE);
  }

  if (verbose && unit_test) {
    printf("1st argument = %s\n", argv[optind]);
    printf("2nd argument = %s\n", argv[optind+1]);
  }

  if (verbose) {
    fprintf(stdout, "Settings for running the program\n");
    fprintf(stdout, "Verbose is %s\n", (verbose ? "ON" : "OFF"));
    fprintf(stdout, "Debug is %s\n", (debug ? "ON" : "OFF"));
    fprintf(stdout, "Unittest is %s\n", (unit_test ? "ON" : "OFF"));
    if (opt_s)  fprintf(stdout, "Secret sequence set to %d\n", opt_s);
  }

  seq1 = (int*)malloc(seqlen*sizeof(int));
  seq2 = (int*)malloc(seqlen*sizeof(int));
  cpy1 = (int*)malloc(seqlen*sizeof(int));
  cpy2 = (int*)malloc(seqlen*sizeof(int));

  // check for -u option, and if so run a unit test on the matching function
  if (unit_test && argc > optind+1) { // more arguments to process; only needed with -u 
    strcpy(str_in, argv[optind]);
    opt_m = atoi(str_in);
    strcpy(str_in, argv[optind+1]);
    opt_n = atoi(str_in);
    // CALL a test-matches function; see testm.c for an example implementation
    readSeq(seq1, opt_m); // turn the integer number into a sequence of numbers
    readSeq(seq2, opt_n); // turn the integer number into a sequence of numbers
    if (verbose)
      fprintf(stdout, "Testing matches function with sequences %d and %d\n", opt_m, opt_n);
    res_matches = countMatches(seq1, seq2);
    showMatches(res_matches, seq1, seq2, 1);
    exit(EXIT_SUCCESS);
  } else {
    /* nothing to do here; just continue with the rest of the main fct */
  }

  if (opt_s) { // if -s option is given, use the sequence as secret sequence
    if (theSeq==NULL)
      theSeq = (int*)malloc(seqlen*sizeof(int));
      readSeq(theSeq, opt_s);
    if (verbose) {
      fprintf(stderr, "Running program with secret sequence:\n");
      showSeq(theSeq);
    }
  }
  
  // -------------------------------------------------------
  // LCD constants, hard-coded: 16x2 display, using a 4-bit connection
  bits = 4; 
  cols = 16; 
  rows = 2; 
  // -------------------------------------------------------

//   printf ("Raspberry Pi LCD driver, for a %dx%d display (%d-bit wiring) \n", cols, rows, bits) ;

  if (geteuid () != 0)
    fprintf (stderr, "setup: Must be root. (Did you forget sudo?)\n") ;

  // init of guess sequence, and copies (for use in countMatches)
  attSeq = (int*) malloc(seqlen*sizeof(int));
  cpy1 = (int*)malloc(seqlen*sizeof(int));
  cpy2 = (int*)malloc(seqlen*sizeof(int));

  // -----------------------------------------------------------------------------
  // constants for RPi2
  gpiobase = 0x3F200000 ;

  // -----------------------------------------------------------------------------
  // memory mapping 
  // Open the master /dev/memory device

  if ((fd = open ("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC) ) < 0)
    return failure (FALSE, "setup: Unable to open /dev/mem: %s\n", strerror (errno)) ;

  // GPIO:
  gpio = (uint32_t *)mmap(0, BLOCK_SIZE, PROT_READ|PROT_WRITE, MAP_SHARED, fd, gpiobase) ;
  if ((int32_t)gpio == -1)
    return failure (FALSE, "setup: mmap (GPIO) failed: %s\n", strerror (errno)) ;

  // -------------------------------------------------------
  // Configuration of LED and BUTTON

  pinMode(gpio,LED, OUTPUT);  // Green LED
  pinMode(gpio,LED2, OUTPUT);    // Red LED
  pinMode(gpio,BUTTON, INPUT);  // Green LED
  
  // -------------------------------------------------------
  // INLINED version of lcdInit (can only deal with one LCD attached to the RPi):
  // you can use this code as-is, but you need to implement digitalWrite() and
  // pinMode() which are called from this code
  // Create a new LCD:
  lcd = (struct lcdDataStruct *)malloc (sizeof (struct lcdDataStruct)) ;
  if (lcd == NULL)
    return -1 ;

  // hard-wired GPIO pins
  lcd->rsPin   = RS_PIN ;
  lcd->strbPin = STRB_PIN ;
  lcd->bits    = 4 ;
  lcd->rows    = rows ;  // # of rows on the display
  lcd->cols    = cols ;  // # of cols on the display
  lcd->cx      = 0 ;     // x-pos of cursor
  lcd->cy      = 0 ;     // y-pos of curosr

  lcd->dataPins [0] = DATA0_PIN ;
  lcd->dataPins [1] = DATA1_PIN ;
  lcd->dataPins [2] = DATA2_PIN ;
  lcd->dataPins [3] = DATA3_PIN ;
  // lcd->dataPins [4] = d4 ;
  // lcd->dataPins [5] = d5 ;
  // lcd->dataPins [6] = d6 ;
  // lcd->dataPins [7] = d7 ;

  // lcds [lcdFd] = lcd ;

  digitalWrite (gpio, lcd->rsPin,   0) ; pinMode (gpio, lcd->rsPin,   OUTPUT) ;
  digitalWrite (gpio, lcd->strbPin, 0) ; pinMode (gpio, lcd->strbPin, OUTPUT) ;

  for (i = 0 ; i < bits ; ++i)
  {
    digitalWrite (gpio, lcd->dataPins [i], 0) ;
    pinMode      (gpio, lcd->dataPins [i], OUTPUT) ;
  }
  delay (35) ; // mS

// Gordon Henderson's explanation of this part of the init code (from wiringPi):
// 4-bit mode?
//	OK. This is a PIG and it's not at all obvious from the documentation I had,
//	so I guess some others have worked through either with better documentation
//	or more trial and error... Anyway here goes:
//
//	It seems that the controller needs to see the FUNC command at least 3 times
//	consecutively - in 8-bit mode. If you're only using 8-bit mode, then it appears
//	that you can get away with one func-set, however I'd not rely on it...
//
//	So to set 4-bit mode, you need to send the commands one nibble at a time,
//	the same three times, but send the command to set it into 8-bit mode those
//	three times, then send a final 4th command to set it into 4-bit mode, and only
//	then can you flip the switch for the rest of the library to work in 4-bit
//	mode which sends the commands as 2 x 4-bit values.

  if (bits == 4)
  {
    func = LCD_FUNC | LCD_FUNC_DL ;			// Set 8-bit mode 3 times
    lcdPut4Command (lcd, func >> 4) ; delay (35) ;
    lcdPut4Command (lcd, func >> 4) ; delay (35) ;
    lcdPut4Command (lcd, func >> 4) ; delay (35) ;
    func = LCD_FUNC ;					// 4th set: 4-bit mode
    lcdPut4Command (lcd, func >> 4) ; delay (35) ;
    lcd->bits = 4 ;
  }
  else
  {
    failure(TRUE, "setup: only 4-bit connection supported\n");
    func = LCD_FUNC | LCD_FUNC_DL ;
    lcdPutCommand  (lcd, func     ) ; delay (35) ;
    lcdPutCommand  (lcd, func     ) ; delay (35) ;
    lcdPutCommand  (lcd, func     ) ; delay (35) ;
  }

  if (lcd->rows > 1)
  {
    func |= LCD_FUNC_N ;
    lcdPutCommand (lcd, func) ; delay (35) ;
  }

  // Rest of the initialisation sequence
  lcdDisplay     (lcd, TRUE) ;
  lcdCursor      (lcd, FALSE) ;
  lcdCursorBlink (lcd, FALSE) ;
  lcdClear       (lcd) ;

  lcdPutCommand (lcd, LCD_ENTRY   | LCD_ENTRY_ID) ;    // set entry mode to increment address counter after write
  lcdPutCommand (lcd, LCD_CDSHIFT | LCD_CDSHIFT_RL) ;  // set display shift to right-to-left

  // END lcdInit ------
  // -----------------------------------------------------------------------------
  // Start of game

  
// Display welcome message on LCD
  fprintf(stderr,"Printing welcome message on the LCD display ...\n");
  lcdPosition (lcd, 0, 0) ; 
  lcdPuts(lcd, "Let's Play");
  lcdPosition(lcd, 1, 1);
  lcdPuts(lcd, "MasterMind!");
  delay(3000);
  lcdClear(lcd);

  
// Display a greeting message
// SURNAME : PRINTO 
// FIRST FIVE LETTERS : PRINT
  lcdPosition (lcd, 0, 0) ; 
  lcdPuts (lcd, "HI, PRINT!") ;
  lcdPosition (lcd, 0, 1) ; 
  lcdPuts (lcd, "            ") ;
  delay(3000);
  lcdClear(lcd);


  // Show line to point to the leds
  lcdPosition (lcd, 0, 0) ; 
  lcdPuts (lcd, "------------->") ;
  lcdPosition (lcd, 0, 1) ; 
  lcdPuts (lcd, "            ") ;
  delay(1000);
  lcdClear(lcd);


// Run LED using characters from surname
  char name[] = "PRINT";
  processName(name);



  /* initialise the secret sequence */
  if (!opt_s)  // If no secret provided via -s, generate random one
    initSeq();
  if (debug)   // Optional: print secret to console for debugging
    showSeq(theSeq);


  //  Prompt user to press ENTER to start the game
  lcdPosition (lcd, 0, 0) ; 
  lcdPuts(lcd, "Enter");
  lcdPosition(lcd, 0, 1);
  lcdPuts(lcd, "to start");
  waitForEnter();

  
  // -----------------------------------------------------------------------------
  // +++++ main loop

  digitalWrite(gpio,LED,0);
  digitalWrite(gpio,LED2,0);

  while (!found && attempts<6) {
    attempts++;
    int inputs = 0;
    lcdClear(lcd);
    printf("Round Number: %d\n", attempts);

      // Display round number on LCD
    
    char roundString[32];
    lcdPosition(lcd, 0, 0);
    lcdPuts(lcd, "Initiate");
    lcdPosition(lcd, 0, 1);
    sprintf(roundString, "Round: %d", attempts);
    lcdPuts(lcd, roundString);
    delay(2000);
    lcdClear(lcd);

      // Input loop for each digit in sequence

    while (inputs < SEQL) {
        int buttonPressed = 0;
        time_out = 0;
    
        
        // Prompt user for input
        printf("\nInput %d of %d", inputs + 1, SEQL);
        char posMsg[32];
        sprintf(posMsg, "Input %d of %d", inputs + 1, SEQL);
        lcdPosition(lcd, 0, 0);
        lcdPuts(lcd, posMsg);
        lcdPosition(lcd, 0, 1);
        printf("\nPRESS BUTTON\n");
        lcdPuts(lcd, "PRESS BUTTON");
        delay(1000);
        lcdClear(lcd);


         // Wait for the first press to start timer
        waitForButton(gpio, BUTTON);
        buttonPressed++;


        // Display button press count
        lcdPosition(lcd, 0, 0);
        char buttonMsg[32];
        lcdPuts(lcd, "Button pressed");
        lcdPosition(lcd, 0, 1);
        sprintf(buttonMsg,"Current count: %d\n", buttonPressed);
        lcdPuts(lcd, buttonMsg);
        
        printf("\nButton pressed. Current count: %d\n", buttonPressed);


         // Start timeout countdown
        initITimer(3000000);
        printf("Timer started\n");
        
        // Count additional presses within 3 seconds
        while (!time_out && buttonPressed < COLS) {
            if (readButton(gpio, BUTTON)) {
                waitForButton(gpio, BUTTON);
                buttonPressed++;
                 
                lcdPosition(lcd, 0, 0);
                lcdPuts(lcd, "Button pressed");
                lcdPosition(lcd, 0, 1);
                sprintf(buttonMsg,"Current count: %d\n", buttonPressed);
                lcdPuts(lcd, buttonMsg);
                printf("\nButton pressed again. Current count: %d\n", buttonPressed);
                printf("Timer restarted\n");

                 // Restart timer after every valid press
                initITimer(3000000);
            }
        }
        // Timeout occurred
        if (time_out) {
            lcdClear(lcd);
            lcdPosition(lcd, 0, 0);
            lcdPuts(lcd, "TIMEOUT");
            delay(2000);
            lcdClear(lcd);
            printf("TIMEOUT\n");
        }
        
        // Blink LEDs to acknowledge input
        blinkN(gpio, LED2, 1);
        
        blinkN(gpio, LED, buttonPressed);  // Green blinks the number of times the button was pressed
    

        // Store input and show it on LCD
        attSeq[inputs] = buttonPressed;
        lcdClear(lcd);
        printf("\nInput %d: %d presses\n", inputs + 1, buttonPressed);
        char inputMsg[32];
        sprintf(inputMsg, "Input %d:", inputs + 1);
        char inputPress[32];
        sprintf(inputPress, "%d presses", buttonPressed);
        lcdPosition(lcd, 0, 0);
        lcdPuts(lcd, inputMsg);
        lcdPosition(lcd, 0, 1);
        lcdPuts(lcd, inputPress);
        delay(2000);
        lcdClear(lcd);
    
        
        inputs++;
        delay(600);
    }
    
    // Indicate end of input sequence 
    blinkN(gpio, LED2, 2);


    

    int *matches = countMatches(attSeq, theSeq);
    showMatches(matches,attSeq,theSeq,1);

    exact = matches[0];
    contained = matches[1];


    // Show exact matches using green LED and LCD
    lcdClear(lcd);
    blinkN(gpio, LED, exact);
    sprintf(buf, "%d Exact", exact);
    lcdPosition(lcd, 1, 0);
    lcdPuts(lcd, buf);


    //Separatoe
    blinkN(gpio, LED2, 1);


     //Show approximate matches
    blinkN(gpio,LED, contained);
    sprintf(buf, "%d Approximate", contained);
    lcdPosition(lcd, 1, 1);
    lcdPuts(lcd, buf);

    delay(3000);

    lcdClear(lcd);


    // Check if the user has won
    if (matches[0]==SEQL){
      found = 1;
      break;
    }else{
        // Reset input for next round
      for (int i = 0 ; i< SEQL ; i++){
        attSeq[i] = 0;
      }
    }

     // Red blink to indicate round ended
    blinkN(gpio,LED2,3);
    delay(200);

  }
  if (found) {
      printf("\n");
      printf("SUCCESS");

      lcdPosition (lcd, 0, 0) ; 
      lcdPuts(lcd, "SUCCESS");
      lcdPosition (lcd, 0, 1) ;
      lcdPuts(lcd, "GREAT JOB  :)");
      delay(3000);
      lcdClear(lcd);

      // Show attempt count
      char attemptS[32];
      lcdPosition (lcd, 0, 0) ; 
      lcdPuts(lcd, "Number of ");
      lcdPosition(lcd, 0, 1);
      sprintf(attemptS, "Attempts : %d", attempts);
      lcdPuts(lcd, attemptS);
      
       // Success LED sequence
      digitalWrite(gpio,LED2,HIGH);
      blinkN(gpio,LED,3);
      delay(200);
      digitalWrite(gpio,LED2,LOW);

      delay(2000);
      lcdClear(lcd);


      lcdPosition (lcd, 0, 0) ; 
      lcdPuts(lcd, "GAME");
      lcdPosition (lcd, 0, 1) ;
      lcdPuts(lcd, "TERMINATED");
      delay(2000);
      lcdClear(lcd);




  } else {

    printf( "YOU LOST!!!!");
    lcdPosition (lcd, 0, 0) ; 
      lcdPuts(lcd, "YOU ARE");
      lcdPosition (lcd, 0, 1) ;
      lcdPuts(lcd, "DOOMED   :(");
      delay(3000);
      lcdClear(lcd);

  }

  free(theSeq);
  free(seq1);
  free(seq2);
  free(cpy1);
  free(cpy2);
  free(attSeq);
  free(lcd);
  return 0;
}

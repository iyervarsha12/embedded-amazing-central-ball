#include <p33Fxxxx.h>
//do not change the order of the following 3 definitions
#define FCY 12800000UL 
#include <stdio.h>
#include <libpic30.h>
#include <stdlib.h>
#include <uart.h>
#include "lcd.h"
#include "led.h"
#include "types.h"
#include <stdbool.h>

/* Initial configuration by EE */
// Primary (XT, HS, EC) Oscillator with PLL
_FOSCSEL(FNOSC_PRIPLL);

// OSC2 Pin Function: OSC2 is Clock Output - Primary Oscillator Mode: XT Crystal
_FOSC(OSCIOFNC_OFF & POSCMD_XT); 

// Watchdog Timer Enabled/disabled by user software
_FWDT(FWDTEN_OFF);

// Disable Code Protection
_FGS(GCP_OFF);  


int X_READ = 0; 
int Y_READ = 1; 

//initialize values to represent the range of pulses to send to the motor
double pulseMin = 0.9;
double pulseMax = 2.1;

// Positions hardcoded by figuring out from CS654 Lab5 for the given board
int boardMinX = 200; 
int boardMaxX = 2900;
int boardMinY = 408;
int boardMaxY = 2919;


//the constants and history values for PID control: after filtering
// Has to be done using trial and error
double kpx = 0.175;
double kdx = 1.7;
double kix = 0.002; //PERFECT

double kpy = 0.175;
double kdy = 1.7;
double kiy = 0.002;


int errSize = 10;

// The values closest to center are 1550, 1780. Ask Vi for photos. 
int xMidpoint = 1550; 
int yMidpoint = 1780; 


// Butterworth filter order 4
int N = 4; 
double a[] = {1, -2.06513978, 1.51999264, -0.38606337};
double b[] = {0.00859869, 0.02579606, 0.02579606, 0.00859869};
int xHistory[] = {0,0,0,0};
double xFilterHistory[] = {0,0,0,0};
int yHistory[] = {0,0,0,0};
double yFilterHistory[]= {0,0,0,0};

//function to set the pulse width sent to thxHistorye x motor based on current x position.
//Note that OC8RS is set to PR2 minus the desired pulse width. Since the output
// compare sends an inverted signal, we set it to produce the desired high pulse
// at the END of the 20 ms period. Combining that with the low pulse at the start
// of the following period, we can mimic the actual desired signal.
void setXMotor(float x)
{
        //the value of OC8RS is 200 times the desired pulse width in ms, so
        // we must multiply the calculated pulse width by 200.
        OC8RS = PR2 - 200*x;
}

//function to set pulse width send to y motor based on y position.
//follows same logic as setXMotor()
void setYMotor(float y)
{
        OC7RS = PR2 - 200*y;
}

//  sets i/o pins to sample the x position and put it into X_READ
void readXBoard() 
{
    //set up the I/O pins E1, E2, E3 so that the touchscreen X-coordinate pin
    //connects to the ADC
    CLEARBIT(LATEbits.LATE1);
    SETBIT(LATEbits.LATE2);
    SETBIT(LATEbits.LATE3);
    AD1CHS0bits.CH0SA = 0xF;  //sample AN15
    __delay_ms(20);
    SETBIT(AD1CON1bits.SAMP);   //begin to sample
    while(!AD1CON1bits.DONE);   //wait until sampling is done
    X_READ = ADC1BUF0;      
    CLEARBIT(AD1CON1bits.DONE);     //reset done flag

}
//  sets i/o pins to sample the y position and put it into Y_READ
void readYBoard() 
{
    //set up the I/O pins E1, E2, E3 so that the touchscreen Y-coordinate pin
    //connects to the ADC
    SETBIT(LATEbits.LATE1);
    CLEARBIT(LATEbits.LATE2);
    CLEARBIT(LATEbits.LATE3);
    AD1CHS0bits.CH0SA = 0x9;  //sample AN9
    __delay_ms(20);
    SETBIT(AD1CON1bits.SAMP);   //begin to sample
    while(!AD1CON1bits.DONE);   //wait until sampling is done
    Y_READ = ADC1BUF0;  
    CLEARBIT(AD1CON1bits.DONE);     //reset done flag
    
}

//function to calculate pulse length given the value range and current value
// for x or y on boardxHistory
double positionToPulse(int min, int max, int pos)
{
    double ratio = (double)(pos-min) / (double)(max-min);
    double pulse = ratio * (pulseMax-pulseMin) + pulseMin;
    return pulse;
}

void shiftDownDouble(double *lst, int s)
{
    int i;
    for (i = s - 1; i > 0; i--){
        lst[i] = lst[i-1];
    }
    lst[0] = 0;
}

void shiftDown(int *lst, int s)
{
    int i;
    for (i = s - 1; i > 0; i--){
        lst[i] = lst[i-1];
    }
    lst[0] = 0;
}
int getSum(int *lst, int s)
{
    int i;
    int sum = 0;
    for(i = 0; i < s; i++){
        sum += lst[i];
    }
    return sum;
}


double filterX(int x)
{   
    shiftDownDouble(xFilterHistory, N);
    shiftDown(xHistory, N);
    xHistory[0] = x;
    double sum = 0;
    int i;
    for(i = 0; i < N; i++){
        sum += xHistory[i] * b[i];
        if(i > 0) {
            sum -= xFilterHistory[i] * a[i];
        }
    }
    xFilterHistory[0] = sum;
    return sum;
}
double filterY(int y)
{
    shiftDownDouble(yFilterHistory, N);
    shiftDown(yHistory, N);
    yHistory[0] = y;
    double sum = 0;
    int i;
    for(i = 0; i < N; i++){
        sum += yHistory[i] * b[i];
        if(i > 0) {
            sum -= yFilterHistory[i] * a[i];
        }
    }
    yFilterHistory[0] = sum;
    return sum;
}

int main(){
	/* Initialization Sequence */
	__C30_UART=1;	
    led_initialize();
    lcd_locate(0,0);
    
    //set up ADC 1
    CLEARBIT(AD1CON1bits.ADON);
    SETBIT(AD1CON1bits.AD12B); //set 12b Operation Mode
    AD1CON1bits.FORM = 0; //set integer output
    AD1CON1bits.SSRC = 0x7; //set automatic conversion
    //Configure AD1CON2
    AD1CON2 = 0; //not using scanning sampling
    //Configure AD1CON3
    CLEARBIT(AD1CON3bits.ADRC); //internal clock source
    AD1CON3bits.SAMC = 0x1F; //sample-to-conversion clock = 31Tad
    AD1CON3bits.ADCS = 0x2; //Tad = 3Tcy (Time cycles)
    //Leave AD1CON4 at its default value
    //enable ADC
    SETBIT(AD1CON1bits.ADON);

    //set up ADC 2
    CLEARBIT(AD2CON1bits.ADON); //disable ADC
    CLEARBIT(AD2CON1bits.AD12B);    //set 10 bit operation mode (as in manual example)
    AD2CON1bits.FORM = 0;       //set integer output
    AD2CON1bits.SSRC = 0x7;     //set auto conversion
    AD2CON2 = 0;                //disable scanning sampling
    CLEARBIT(AD2CON3bits.ADRC); //set internal clock source
    AD2CON3bits.SAMC = 0x1F;    //sample to conversion clock set as shown in manual
    AD2CON3bits.ADCS = 0x2;     //time cycles set as in manual
    SETBIT(AD2CON1bits.ADON);   //turn on ADC
    
    //setup Timer 2    filterX
    CLEARBIT(T2CONbits.TON); // Disable Timer
    CLEARBIT(T2CONbits.TCS); // Select internal instruction cycle clock
    CLEARBIT(T2CONbits.TGATE); // Disable Gated Timer mode
    TMR2 = 0x00; // Clear timer register
    T2CONbits.TCKPS = 0b10; // Select 1:64 Prescaler
    CLEARBIT(IFS0bits.T2IF); // Clear Timer2 interrupt status flag
    CLEARBIT(IEC0bits.T2IE); // Disable Timer2 interrupt enable control bit
    PR2 = 4000; // Set timer period 20ms:
    
    CLEARBIT(TRISDbits.TRISD7); /* Set OC8 as output */
    OC8R = 3700; /* Set the initial duty cycle to 5ms*/
    OC8RS = 3700; /* Load OCRS: next pwm duty cycle */
    OC8CON = 0x0006; /* Set OC8: PWM, no fault check, Timer2 */
    
    CLEARBIT(TRISDbits.TRISD6); /* Set OC7 as output */
    OC7R = 3700; /* Set the initial duty cycle to 5ms*/
    OC7RS = 3700; /* Load OCRS: next pwm duty cycle */
    OC7CON = 0x0006; /* Set OC8: PWM, no fault check, Timer2 */
    SETBIT(T2CONbits.TON); // Enable Timer

    //set up the I/O pins E1, E2, E3 to be output pins
    CLEARBIT(TRISEbits.TRISE1); //I/O pin set to output
    CLEARBIT(TRISEbits.TRISE2); //I/O pin set to output
    CLEARBIT(TRISEbits.TRISE3); //I/O pin set to output
    
    //set y to tilt all the way over so we can focus on x for now
    int xDiff = 0;
    int yDiff = 0;
    double xDiffKp = 0;
    double xDiffKd = 0;
    double yDiffKp = 0;
    double yDiffKd = 0;
    double finalXDiff = 0;
    double finalYDiff = 0;
    int prevxdiff = 0;
    int prevydiff = 0;
    double xRes = 0.9;
    double yRes = 0.9;
    
    int xErrs[] = {0,0,0,0,0,0,0,0,0,0};
    int xErrSum = 0;
    int yErrs[] = {0,0,0,0,0,0,0,0,0,0};
    int yErrSum = 0;
    
    double xreadfiltered = 0;
    double yreadfiltered = 0;

    lcd_clear();
    while(1){

        readXBoard();
        readYBoard();
        
        xreadfiltered = filterX(X_READ);
        yreadfiltered = filterY(Y_READ);

        xDiff = xMidpoint - xreadfiltered;
        yDiff  = yMidpoint - yreadfiltered;

        // Kd control
        xDiffKd = xDiff - prevxdiff;
        xDiffKd = kdx * xDiffKd;
        yDiffKd = yDiff - prevydiff;
        yDiffKd = kdy * yDiffKd;
        
        //ki control
        xErrSum = getSum(xErrs, errSize) * kix;
        yErrSum = getSum(yErrs, errSize) * kiy;
        
        
        // Kp control
        xDiffKp = xDiff * kpx;
        yDiffKp = yDiff * kpy;
        
        finalXDiff = xDiffKp + xDiffKd + xErrSum;
        finalYDiff = yDiffKp + yDiffKd + yErrSum;
        
        
        xRes = positionToPulse(xMidpoint - boardMaxX, xMidpoint - boardMinX, finalXDiff);
        yRes = positionToPulse(yMidpoint - boardMaxY, yMidpoint - boardMinY, finalYDiff);

        if (xRes < pulseMin) {
            setXMotor(pulseMin);
        } else if (xRes > pulseMax) {
            setXMotor(pulseMax);
        } else {
            setXMotor(xRes);
        }
        if (yRes < pulseMin) {
            setYMotor(pulseMin);
        } else if (yRes > pulseMax) {
            setYMotor(pulseMax);
        } else {
            setYMotor(yRes);
        }
        
        prevxdiff = xDiff;
        shiftDown(xErrs, errSize);
        xErrs[0] = xDiff;
        prevydiff = yDiff;
        shiftDown(yErrs, errSize);
        yErrs[0] = yDiff;
     
        
        __delay_ms(10);
    }
    
    return 0;
}



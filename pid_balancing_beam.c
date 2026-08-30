#include <hidef.h>
#include <mc9s12dg256.h>

//Global Vars
//===================================================
volatile int encoder_position = 0;
int increment_mode = 1;

//Scaled by 100
int P = 300;
int I = 1;
int D = 1000;

//7Seg values 0 - 9
const unsigned char segLUT[10] = {
    0x3F, // 0
    0x06, // 1
    0x5B, // 2
    0x4F, // 3
    0x66, // 4
    0x6D, // 5
    0x7D, // 6
    0x07, // 7
    0x7F, // 8
    0x6F  // 9
};
//===================================================

//Function Prototypes
void encoder_init(void);
void motor_init(void);
void set_motor(int value);
void run_PID(void);
void delay(int quarter_ms);
void switch_init(void);
void check_switches(void);
void display_init(void);
void display_PID(void);
void display_encoder(void);
int is_PID_mode(void);


//Seven Seg Display
void display_init(void){
    DDRB = 0xFF;  // segments
    DDRP |= 0x0F; // digit select (PP0-PP3)
    PERP |= 0x0F; //enable pullups
}

void display_PID(void){
    int d2 = (P/100) % 10; // leftmost
    int d1 = I % 10;       // middle
    int d0 = (D/1000) % 10; // rightmost

    // Digit 2
    PTP = 0x0F;
    PORTB = segLUT[d2];
    PTP = 0x0D;
    delay(2);

    // Digit 1
    PTP = 0x0F;
    PORTB = segLUT[d1];
    PTP = 0x0B;
    delay(2);

    // Digit 0 (rightmost)
    PTP = 0x0F;
    PORTB = segLUT[d0];
    PTP = 0x07;
    delay(2);
}

void display_encoder(void){
    int value = encoder_position;
    int abs_val;
    int i;
    unsigned char digits[3];

    //handle sign
    if (value < 0)
    {
        digits[0] = 0x40;   //display -
        abs_val = -value;
    }
    else
    {
        digits[0] = 0x00; //display blank
        abs_val = value;
    }

    // limit to 2 dig (3 not needed for display 99 close to a half turn, locks to 99/-99 past 99/-99)
    if (abs_val > 99) abs_val = 99;

    //Split digits
    digits[1] = segLUT[(abs_val / 10) % 10];
    digits[2] = segLUT[abs_val % 10];

    //multiplexing
    for (i = 0; i < 3; i++){
        PTP = 0x0F; //Turn off all digits
        PORTB = digits[i];

        PTP = ~(1 << i+1);  //shift based on i to trigger correct display
        delay(2);
    }
}


//Mode setting (used in main function)
int is_PID_mode(void){
    return (PTH & 0x80);   // PH7 dip switch 1
}


//Switch Code
void switch_init(void){
    DDRH &= ~0x0F;      // PH0-PH3 as inputs (SW5 - SW2)
}

void check_switches(void){
    unsigned char sw;
    sw = ~PTH & 0x0F;   //Read and invert - active low

    // SW5 (PH0) toggle increment/decrement mode
    if (sw & 0x01){
        delay(50);           // debounce
        sw = ~PTH & 0x0F;    // read after debounce
        if (sw & 0x01){
            increment_mode = !increment_mode; //toggle mode
            while (~PTH & 0x01); //wait for release
        }
    }


    // SW2 (PH3) - modify P
    if (sw & 0x08){
        delay(50);
        sw = ~PTH & 0x0F;
        if (sw & 0x08){
            if (increment_mode)
              P += 100;
            else
              P -= 100;

            if (P < 0) P = 0; // set lower bound
            if (P > 900) P = 900; //set upper bound
            while (~PTH & 0x08);
        }
    }

    // SW3 (PH2) - modify I
    if (sw & 0x04){
        delay(50);
        sw = ~PTH & 0x0F;
        if (sw & 0x04){
            if (increment_mode)
              I += 1;
            else
              I -= 1;
            if (I < 0) I = 0;
            if (I > 9) I = 9;
            while (~PTH & 0x04);
        }
    }

    // SW4 (PH1) - modify D
    if (sw & 0x02){
        delay(50);
        sw = ~PTH & 0x0F;
        if (sw & 0x02){
            if (increment_mode)
              D += 1000;
            else
              D -= 1000;
            if (D < 0) D = 0;
            if (D > 9000) D = 9000;
            while (~PTH & 0x02);
        }
    }
}




//Motor
void motor_init(void){
    COPCTL = 0x00;  // Disables watch dog
    DDRP |= 0b00000001; //  the data direction of the enable pin PP0 to output
    DDRT |= 0b00001100;
    PTT &= ~0b00001100;

    PWME   &= ~0b00000001;//turn PWM CH0 off

    PWMCLK |= 0b00000001; //Sets PWM clock selection of CH0 to Clock A
    PWMPRCLK = 0x00; //use bus clock for clock A

    PWMPOL |= 0b00000001; //polarity - high when duty cycle is set otherwise low
    PWMCAE &= ~0b00000001; //left alligned output
    PWMCTL = 0;            //8 bit mode

    PWMPER0 = 255; //DTY cycle of 255 is 100%
    PWMDTY0 = 0;

    PWMCNT0 = 0; //clear the count

    PWME |= 0b00000001;//turn PWM CH0 on

    PTT &= ~0b00001000;   //PB3 low
    PTT &= ~0b00000100;   // PB2 low
}

void set_motor(int value){
    int motor_value;
    unsigned char ptt_value;
    ptt_value = PTT;
    PWMDTY0 = 0;

    //maximum bound
    if (value > 255)  value = 255;
    if (value < -255) value = -255;

    //minimum to overcome friction
    if ((value < 25)&&(value > 0)) value = 25;
    if ((value > -25)&&(value < 0))value = -25;

    if (value > 0)
    {
        ptt_value &= ~0b00001000;   // PT3 low (ALWAYS LOW THEN HIGH)
        ptt_value |=  0b00000100;   // PT2 high
        motor_value = value;
    }
    else if (value < 0)
    {
        ptt_value &= ~0b00000100;   // PT2 low (ALWAYS LOW THEN HIGH)
        ptt_value |=  0b00001000;   // PT3 high
        motor_value = -value;       // invert negative to positive
    }
    else
    {
        // no input
        ptt_value &= ~0b00001100;
        motor_value = 0;
    }

    //update reg values
    PTT = ptt_value;
    PWMDTY0 = motor_value;


}


//Encoder
void encoder_init(void){
    TSCR1 = 0x80;     // timer on
    TSCR2 = 0x00;     // no prescaler (unsure if line needed)

    DDRT &= ~0x01;    // PT0 input

    TIOS &= ~0x01;    // input capture

    TCTL4 &= ~0x03;   // clear edge bits
    TCTL4 |=  0x03;   // rising edge and falling edge

    TFLG1 = 0xFF;     // clear flags
    TIE   = 0x01;     // enable TC0 interrupt
}

//Encoder ISR
#pragma CODE_SEG __NEAR_SEG NON_BANKED
interrupt 8 void input_capture_isr(void){
    unsigned char a;
    unsigned char b;

    TFLG1 = 0x01; //clear flag

    // This logic ensures that there is a valid encoder B reading on an encoder A input.
    a = !!(PTT & 0x01);  // PT0 normalized to 0 or 1
    b = !!(PTT & 0x02);  // PT1 normalized to 0 or 1

    if (a == b)
        encoder_position++; // same state, forward, increment
    else
        encoder_position--; //different state, reverse, decrement

}
#pragma CODE_SEG DEFAULT


// Delay
void delay(int quarter_ms){
  volatile int i, j;
  for(i = 0; i < quarter_ms; i++){
    for(j = 0; j < 450; j++); //.25 ms
  }
}


//PID control
void run_PID(void){

    int error;
    int derivative;
    int output;

    //stays the same between calls
    static int previous_error = 0;
    static int integral = 0;

    error = -encoder_position;

    //integral is sum of past errors (discrete time intervals, Riemann sum)
    integral += error;

    //bound the integral so you dont get too much overshoot (if you hold down one side fot too long)
    if (integral > 2000) integral = 2000;
    if (integral < -2000) integral = -2000;

    //slope (derivative) at a given instance is (current error - previous error)/discrete time interval (delay used)
    derivative = error - previous_error;

    output = ((P * error) + (I * integral) + (D * derivative))/100; //divide by 100 scale

    previous_error = error; //store previous error for derivative

    set_motor(output);

    delay(1); //discrete time interval
}



//main call
void main(void){
    DisableInterrupts;

    motor_init();
    encoder_init();
    switch_init();
    display_init();

    EnableInterrupts;

    for(;;){
      check_switches();
      run_PID();

      //Check PID mode to diplay correct ouput
      if (is_PID_mode())
        display_PID();
      else
        display_encoder();
    }

}

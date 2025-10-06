Make a steel ball balance on the center(ish) of the board using PID(proportional, integrative, and derivative) control and pure spunk.
She's a little slow mostly due to servo motors bugging out near the midpoints of the board, but the ball gets there each time! 

Demo video of working board: https://drive.google.com/file/d/1MXpEEHughH0WjXQ7GmnoXIYcvHjWhBBS/view?usp=sharing 

Using the Microchip dsPIC Microcontroller (dsPIC33FJ256MC710) and the Amazing Ball System by Dr. Mancuso, done as a part of CS654 in Boston University.
1. First, read the position of the ball on the touchscreen by sampling and filtering using a butterworth filter to reduce noise.
2. Using PID control, figure out what pulse to send to the servo motors that control the touchscreen positions
3. Send those pulses and set the X and Y motors. Rinse and repeat. Actually don't rinse as we need to keep track of the previous positions for PID control. But still. 

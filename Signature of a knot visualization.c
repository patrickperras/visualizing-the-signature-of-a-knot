// Verwendete Quellen: https://www.mikrocontroller.net/articles/AVR-GCC-Tutorial/Der_UART

#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

// Servo
#define PORT_SERVO	PORTB
#define DDR_SERVO	DDRB
#define BIT_SERVO	0

// Timer1
#define MSK_TCCR1A	0							// CTC
#define MSK_TCCR1B	(1<<CS11)|(1<<WGM12)		// Prescaler 8, CTC
#define MSK_TIMSK1	(1<<OCIE1A)|(1<<OCIE1B)		// Interrupts
#define VAL_OCR1A	39999						// 20ms

// Constants
#define PWM_UNTEN	(500*2)-1					// 500mus = 0°
#define PWM_OBEN	(2500*2)-1					// 2500mus = 180°

// Variables									// Sometimes declaring volatile leads to errors...
volatile int gu8_location = PWM_UNTEN;			// Location of servo
int speed = 10;									// Speed of servo
int gu8_p = 2;									// Positive integer // (not unsigned, but changed later)	
int gu8_q = 5;									// Positive integer ideally coprime to gu8_p // (not unsigned, but changed later)	
// Note: So far only works for sum less than 8
int debuggingmode = 0;							// Shows more information when set

// Complex numbers often used in computation
float one[] = {1,0};							
float imaginary[] = {0,1};

// Strings often used in messages
char textenter[] = "\n";
char textcjoin[] = " + i ";
char textspace[] = " ";
char textline[] = "====================================================================================================";
char textline2[] = "%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%";

// Interrupts
// Interrupt A - every 20ms
ISR(TIMER1_COMPA_vect) {
	PORT_SERVO |= (1<<BIT_SERVO);				// Set Pin High
	if (OCR1B < gu8_location && OCR1B + speed < gu8_location) {					// Update frequency for the location of servo
		OCR1B += speed;
	}
	if (OCR1B > gu8_location && OCR1B - speed > gu8_location) {					// Update frequency for the location of servo
		OCR1B -= speed;
	}
	// OCR1B = gu8_location;					// Immediate change
}

// Interrupt B - frequency depends
ISR(TIMER1_COMPB_vect) {
	PORT_SERVO &= ~(1<<BIT_SERVO);				// Set Pin Low
}

// Sends a character
void transmitc(char message) {
	while(!(UCSR0A & (1 << UDRE0))){}
	UDR0 = message;
}

// Sends a string of characters
void transmits(char * message) {
	int length = 0;
	while(*message){
		transmitc(*message);
		message++;
		length++;
	}
	message -= length;
}

// Sends an integer
void transmiti(int message) {
	char localstr[10];
	itoa(message, localstr, 10);
	transmits(localstr);
}

// Sends a float
void transmitf(float message) {
	char localstr[10];
	dtostrf(message, -9, 5, localstr);
	transmits(localstr);
}

// Receives a character
char receivec() {
	while (!(UCSR0A & (1 << RXC0))){}
	return UDR0;
}

// Receives a string of characters
void receives(char * chat, int size) {
	char message;
	int length = 0;
	
	message = receivec();
	while( message != '\r' && length < size -1) {
		chat[length] = message;
		length++;
		message = receivec();
	}
	message = receivec();						// For the '\n', otherwise causes problems when reading the next string of characters
	chat[length] = '\0';
}

// Does simultaneous row and column operation on cmatrix by adding cnumber times the first row to the rowcolumn-th row and adding the (conjugate of cnumber) times the first column to the rowcolumn-th column. 
void firstentryrowcolumnop (int size, float*** cmatrix, float* cnumber, int rowcolumn) {
	for (int j = 0; j < size; j++) {
		cmatrix[rowcolumn][j][0] += cnumber[0]*cmatrix[0][j][0] - cnumber[1]*cmatrix[0][j][1];
		cmatrix[rowcolumn][j][1] += cnumber[1]*cmatrix[0][j][0] + cnumber[0]*cmatrix[0][j][1];
	}
	for (int i = 0; i < size; i++) {
		cmatrix[i][rowcolumn][0] += cnumber[0]*cmatrix[i][0][0] + cnumber[1]*cmatrix[i][0][1];
		cmatrix[i][rowcolumn][1] += -cnumber[1]*cmatrix[i][0][0] + cnumber[0]*cmatrix[i][0][1];
	}
}

// Uses row and column operations to eliminate entries of the first row and column (apart from the first entry). We will not make use of this function. See the next function
void killfirstrowcolumn (int size, float*** cmatrix) {
	float abssqr = cmatrix[0][0][0]*cmatrix[0][0][0] + cmatrix[0][0][1]*cmatrix[0][0][1];
	float inv[] = {cmatrix[0][0][0]/abssqr,-cmatrix[0][0][1]/abssqr};
	for (int i = 1; i < size; i++) {
		float factor[2];
		factor[0] = -(cmatrix[i][0][0]*inv[0] - cmatrix[i][0][1] * inv[1]);
		factor[1] = -(cmatrix[i][0][1]*inv[0] + cmatrix[i][0][0] * inv[1]);
		firstentryrowcolumnop(size, cmatrix, factor, i);
	}
}

// Uses row and column operations to eliminate entries of the first row and column (apart from the first entry). For a Hermitian matrix the first entry is real, hence the factors for the operations are easier to define
void killfirstrowcolumnhermitian (int size, float*** cmatrix) {
	for (int i = 1; i < size; i++) {
		float factor[2];
		factor[0] = -cmatrix[i][0][0]/cmatrix[0][0][0];
		factor[1] = -cmatrix[i][0][1]/cmatrix[0][0][0];
		firstentryrowcolumnop(size, cmatrix, factor, i);
	}
}

// Swaps the rowcolumn-th row with the first row and the rowcolumn-th column with the first column
void firstswaprowcolumnop (int size, float*** cmatrix, int rowcolumn) {
	for (int i = 0; i < size; i++) {
		float firstcolumnentry[2];
		firstcolumnentry[0] = cmatrix[i][0][0];
		firstcolumnentry[1] = cmatrix[i][0][1];
		cmatrix[i][0][0] = cmatrix[i][rowcolumn][0];
		cmatrix[i][0][1] = cmatrix[i][rowcolumn][1];
		cmatrix[i][rowcolumn][0] = firstcolumnentry[0];
		cmatrix[i][rowcolumn][1] = firstcolumnentry[1];
	}
	for (int j = 0; j < size; j++) {
		float firstrowentry[2];
		firstrowentry[0] = cmatrix[0][j][0];
		firstrowentry[1] = cmatrix[0][j][1];
		cmatrix[0][j][0] = cmatrix[rowcolumn][j][0];
		cmatrix[0][j][1] = cmatrix[rowcolumn][j][1];
		cmatrix[rowcolumn][j][0] = firstrowentry[0];
		cmatrix[rowcolumn][j][1] = firstrowentry[1];
	}
}

// Calculates the signature of a Hermitian matrix by searching for a congruent diagonal matrix. Congruent matrices have the same signature and for a diagonal matrix the eigenvalues can be read off from the diagonal entries.
int computesignature (int size, float*** cmatrix) {
	
	// Debug mode
	if (debuggingmode == 4) {
		transmits(textenter);
		transmits(textline2);
		transmits(textenter);
		transmits(textenter);
		
		for (int row=0; row < size; row++) {
			for(int columns=0; columns < size; columns++) {
				transmitf(cmatrix[row][columns][0]);
				transmits(textcjoin);
				transmitf(cmatrix[row][columns][1]);
				transmits(textspace);
			}
			transmits(textenter);
		}
		
		transmits(textenter);
		transmits(textline2);
		transmits(textenter);
	}
	
	//For 1-by-1 matrices the signature is just the sign of its only entry.
	if (size == 1) {
		if(cmatrix[0][0][0] > 1e-4) {
			return 1;
		}
		if(cmatrix[0][0][0] < -1e-4) {
			return -1;
		}
		return 0;
	}
	
	int sign = 0;
	
	//If the first entry is non-zero we can perform row and column operations simultaneously to erase all other entries in the first row and column. Afterwards we swap the first row/column and the last row/column leaving us with a new matrix of smaller size and one entry on the diagonal.
	if (cmatrix[0][0][0] > 1e-4 || cmatrix[0][0][0] < -1e-4) {
		if (cmatrix[0][0][0] < -1e-4) {
			sign = -1;
		}
		if (cmatrix[0][0][0] > 1e-4) {
			sign = 1;
		}
		killfirstrowcolumnhermitian(size, cmatrix);
		firstswaprowcolumnop(size, cmatrix, size-1);
	}
	else {
		//If the first entry is non-zero, but one of the entries on the diagonal is non-zero we can swap row and columns to get this entry as the first one. Then perform the steps above.
		int index = -1;
		for (int i= 0; i < size; i++) {
			if(cmatrix[i][i][0] > 1e-4 || cmatrix[i][i][0] < -1e-4) {
				index = i;
				break;
			}
		}
		if (index > -1) {
			firstswaprowcolumnop(size, cmatrix, index);
			if (cmatrix[0][0][0] < -1e-4) {
				sign = -1;
			}
			if (cmatrix[0][0][0] > 1e-4) {
				sign = 1;
			}
			killfirstrowcolumnhermitian (size, cmatrix);
			firstswaprowcolumnop(size, cmatrix, size-1);
		}
		else {
			//If all entries on the diagonal are zero, but there are entries with non-zero real part in the first row (and then also on the first column by symmetry) we can add the first row to another row so that this non-zero entry ends up on the diagonal. Then perform the steps above.
			for (int i= 0; i < size; i++) {
				if(cmatrix[i][0][0] > 1e-4 || cmatrix[i][0][0] < -1e-4) {
					index = i;
					break;
				}
			}
			if (index > -1) {
				firstentryrowcolumnop(size, cmatrix, one, index);
				firstswaprowcolumnop(size, cmatrix, index);
				if (cmatrix[0][0][0] < -1e-4) {
					sign = -1;
				}
				if (cmatrix[0][0][0] > 1e-4) {
					sign = 1;
				}
				killfirstrowcolumnhermitian (size, cmatrix);
				firstswaprowcolumnop(size, cmatrix, size-1);
			}
			else {
				//If all entries on the diagonal are zero and the only non-zero entries in the first row are imaginary we can add the first row multiplied by i to another row so that this non-zero entry creates a non-zero entry on the diagonal. Then perform the steps above.
				for (int i= 0; i < size; i++) {
					if(cmatrix[i][0][1] > 1e-4 || cmatrix[i][0][1] < -1e-4) {
						index = i;
						break;
					}
				}
				if (index > -1) {
					firstentryrowcolumnop(size, cmatrix, imaginary, index);
					firstswaprowcolumnop(size, cmatrix, index);
					if (cmatrix[0][0][0] < -1e-4) {
						sign = -1;
					}
					if (cmatrix[0][0][0] > 1e-4) {
						sign = 1;
					}
					killfirstrowcolumnhermitian (size, cmatrix);
					firstswaprowcolumnop(size, cmatrix, size-1);
				}
				else {
					//All entries of the first row (and therefore also columns) are zero, hence we can swap it with the last row (and column) and obtain this way a smaller matrix. The entry on the diagonal is zero.
					sign = 0;
					firstswaprowcolumnop(size, cmatrix, size-1);
				}
				
			}
		}
	}
	return sign + computesignature(size-1, cmatrix);
}

int main(void) {
	
	char chat[20];								// String for receiving
	int size = (gu8_p-1) * (gu8_q-1);			// The size of the matrix we are interested in computing its signature
	int signatures[gu8_p*gu8_q*2];				// We will save all computed signatures here
	int wait = 0;								// For user inputs
	
	// Initialize Servo
	DDR_SERVO |= (1<<BIT_SERVO);
	
	// Initialize Timer
	TCCR1A = MSK_TCCR1A;
	TCCR1B = MSK_TCCR1B;
	TIMSK1 = MSK_TIMSK1;
	OCR1A = VAL_OCR1A;
	OCR1B = PWM_UNTEN;
	
	// Initialize USART
	UBRR0L = 103;
	UCSR0B = (1<<RXEN0)|(1<<TXEN0);
	UCSR0C = (3<<UCSZ00);						// Set frame format: 8data, 1stop bit, no parity	
	
	sei();
	
	// Initialize Seifert matrix
	float *** cmatrix = calloc(size, sizeof(float*));
	for (int i = 0; i < size; i++) {
		cmatrix[i]=calloc(size,sizeof(float*));
		for (int j = 0; j < size; j++) {
			cmatrix[i][j]=calloc(2,sizeof(float));
		}
	}
	
	float rootu[2];								// We need roots of unity to compute the entries of cmatrix
	
	// Strings we use for messages 
	char textstart[] = "If you want to start type: start \n";
	char textstartdebug[] = "For debugging type: startd + 1 for simple, 2 for advanced, 3 for speed, 4 for very advanced \n";
	char textinfo1[] = "The signature at the value ";
	char textinfo2[] = " is \n";
	char textinfo3[] = "The signatures between the value ";
	char textinfo4[] = " and the value ";
	char textinfo5[] = " are \n";
	char textgo[] = "To see the next value type: go \n";
	char textinfo6[] = "All signatures: ";
	char textreset[] = "If you want to start again type: reset \n";
	char textstop[] = "Otherwise type: stop \n";
	char textinfo7[] = "Location of servo ";
	//char textinfo8[] = "Debugging info: ";
	
	int signature;
	int step = (PWM_OBEN-PWM_UNTEN) / (gu8_p * gu8_q);		// The number by which we increase the location of the servo
	
	int reset = 1;
	while(reset) {
		reset = 0;
		
		// Start message
		transmits(textenter);
		transmits(textstart);
		transmits(textstartdebug);
		
		// User input for mode
		wait = 1;
		while(wait) {
			receives(chat, sizeof(chat));
			if (strcmp(chat,"start") == 0) {
				debuggingmode = 0;
				wait = 0;	
			}
			if (strcmp(chat,"startd1") == 0) {
				debuggingmode = 1;
				wait = 0;
			}
			if (strcmp(chat,"startd2") == 0) {
				debuggingmode = 2;
				wait = 0;
			}
			if (strcmp(chat,"startd3") == 0) {
				debuggingmode = 3;
				wait = 0;
			}
			if (strcmp(chat,"startd4") == 0) {
				debuggingmode = 4;
				wait = 0;
			}
			memset(chat, 0, sizeof chat);
		}
		
		for (int k = 0; k < gu8_p * gu8_q; k++) {
			
			rootu[0] = cos(2 * M_PI * k / (gu8_p * gu8_q));
			rootu[1] = sin(2 * M_PI * k / (gu8_p * gu8_q));
			
			// Assign values to the entries of cmatrix
			for (int a = 0; a < gu8_q-1; a++) {
				for (int b = 0; b < gu8_q-1; b ++) {
					for (int i = 0; i < gu8_p-1; i ++) {
						for (int j = 0; j < gu8_p-1; j ++) {
							if (a==b) {
								if (i == j)	{
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = -2 + 2 *rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = 0; // calloc doesnt work reliably...
								}
								else if (i == j+1) {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 1 - rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = - rootu[1];
								}
								else if (i+1 == j) {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 1 - rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = rootu[1];
								}
								else {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 0;
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = 0;
								}
								
							}
							else if (a == b+1) {
								if (i == j)	{
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 1 - rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = - rootu[1];
								}
								else if (i == j+1) {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = -1 + rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = + rootu[1];
								}
								else {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 0;
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = 0;
								}
							}
							else if (a+1 == b) {
								if (i == j)	{
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 1 - rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = + rootu[1];
								}
								else if (i+1 == j) {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = -1 + rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = - rootu[1];
								}
								else {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 0;
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = 0;
								}
							}
							else {
								cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 0;
								cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = 0;
							}
							
						}
						
					}
				}
			}
			
			// Debug mode
			if (debuggingmode == 2) {
				transmits(textenter);
				transmits(textline2);
				transmits(textenter);
				transmits(textenter);
				
				for (int row=0; row < size; row++) {
					for(int columns=0; columns < size; columns++) {
						transmitf(cmatrix[row][columns][0]);
						transmits(textcjoin);
						transmitf(cmatrix[row][columns][1]);
						transmits(textspace);
					}
					transmits(textenter);
				}
				
				transmits(textenter);
				transmits(textline2);
				transmits(textenter);
			}
			
			signature = computesignature(size, cmatrix);
			
			// Output
			transmits(textenter);
			transmits(textinfo1);
			transmitf(rootu[0]);
			transmits(textcjoin);
			transmitf(rootu[1]);
			transmits(textinfo2);
			
			transmiti(signature);
			transmits(textenter);
			
			signatures[2*k] = signature;
			
			transmits(textenter);
			transmits(textinfo3);
			transmitf(rootu[0]);
			transmits(textcjoin);
			transmitf(rootu[1]);
			
			rootu[0] = cos(2 * M_PI * (2*k+1) / (gu8_p * gu8_q*2));
			rootu[1] = sin(2 * M_PI * (2*k+1) / (gu8_p * gu8_q*2));
			
			// Assign values to the entries of cmatrix 
			for (int a = 0; a < gu8_q-1; a++) {
				for (int b = 0; b < gu8_q-1; b ++) {
					for (int i = 0; i < gu8_p-1; i ++) {
						for (int j = 0; j < gu8_p-1; j ++) {
							if (a==b) {
								if (i == j)	{
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = -2 + 2 *rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = 0;
								}
								else if (i == j+1) {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 1 - rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = - rootu[1];
								}
								else if (i+1 == j) {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 1 - rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = rootu[1];
								}
								else {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 0;
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = 0;
								}
								
							}
							else if (a == b+1) {
								if (i == j)	{
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 1 - rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = - rootu[1];
								}
								else if (i == j+1) {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = -1 + rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = + rootu[1];
								}
								else {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 0;
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = 0;
								}
							}
							else if (a+1 == b) {
								if (i == j)	{
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 1 - rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = + rootu[1];
								}
								else if (i+1 == j) {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = -1 + rootu[0];
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = - rootu[1];
								}
								else {
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 0;
									cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = 0;
								}
							}
							else {
								cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][0] = 0;
								cmatrix[a * (gu8_p-1) + i][b* (gu8_p-1) + j][1] = 0;
							}
							
						}
						
					}
				}
			}
			
			// Debug mode
			if (debuggingmode == 2) {
				transmits(textenter);
				transmits(textline2);
				transmits(textenter);
				transmits(textenter);
				
				for (int row=0; row < size; row++) {
					for(int columns=0; columns < size; columns++) {
						transmitf(cmatrix[row][columns][0]);
						transmits(textcjoin);
						transmitf(cmatrix[row][columns][1]);
						transmits(textspace);
					}
					transmits(textenter);
				}
				
				transmits(textenter);
				transmits(textline2);
				transmits(textenter);
			}
			
			signature = computesignature(size, cmatrix);
			
			// Output
			transmits(textinfo4); 
			
			rootu[0] = cos(2 * M_PI * (k+1) / (gu8_p * gu8_q));
			rootu[1] = sin(2 * M_PI * (k+1) / (gu8_p * gu8_q));
			
			transmitf(rootu[0]);
			transmits(textcjoin);
			transmitf(rootu[1]);
			transmits(textinfo5);
			
			transmiti(signature);
			transmits(textenter);
			
			signatures[2*k+1] = signature;
			
			// Ask for next values
			if (k < gu8_p * gu8_q -1) {
				transmits(textenter);
				transmits(textline);
				transmits(textenter);
				transmits(textenter);
				transmits(textgo);
				
				if (debuggingmode != 3) {
					wait = 1;
				}
				
				while(wait) {
					receives(chat, sizeof(chat));
					if (strcmp(chat,"go") == 0) {
						wait = 0;
					}
					memset(chat, 0, sizeof chat);
				}
				
				// Update location of servo
				if (2* (k+1) > gu8_p * gu8_q) {
					gu8_location = PWM_OBEN - (2*(k+1)- gu8_q * gu8_p) * step;
				}
				else {
					gu8_location = PWM_UNTEN + 2* (k+1) * step;
				}
				
				if (debuggingmode > 0) {
					transmits(textenter);
					transmits(textline2);
					transmits(textenter);
					transmits(textenter);
					transmits(textinfo7);
					
					transmiti(k);
					transmits(textspace);
					transmiti(step);
					transmits(textspace);
					transmiti(gu8_location);
					
					transmits(textenter);
					transmits(textline2);
					transmits(textenter);
				}
			}
		}
		
		// Output all computed signatures
		//if (debuggingmode == 1) {
			transmits(textenter);
			transmits(textline2);
			transmits(textenter);
			transmits(textenter);
			transmits(textinfo6);
			
			for (int k = 0; k < gu8_p * gu8_q * 2; k++) {
				transmiti(signatures[k]);
				transmits(textspace);
			}
			
			transmits(textenter);
			transmits(textenter);
			transmits(textline2);
			transmits(textenter);
		//}
		
		transmits(textenter);
		transmits(textreset);
		transmits(textstop);
		
		// User input for reset
		wait = 1;
		while(wait) {
			receives(chat, sizeof(chat));
			if (strcmp(chat,"reset") == 0) {
				reset = 1;
				gu8_location = PWM_UNTEN;
				wait = 0;
			}
			if (strcmp(chat,"stop") == 0) {
				wait = 0;
			}
			memset(chat, 0, sizeof chat);
		}
	
	}
	
	free(cmatrix);
	
	return 0;
	
}

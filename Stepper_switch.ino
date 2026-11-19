
 
const int stepPin = 27; 
const int dirPin = 14; 
const int buttonPin = 21;

int buttonState = 0;

int motorDirection = HIGH;   
int finished = 10000; 
int count = 0;

void setup() {
  Serial.begin(9600);
  // Enable the internal pull-up resistor:
  pinMode(buttonPin, INPUT_PULLUP); 
  pinMode(stepPin, OUTPUT); 
  pinMode(dirPin, OUTPUT);

  digitalWrite(dirPin, motorDirection);

}

void loop() {
  buttonState = digitalRead(buttonPin);

  // With INPUT_PULLUP, LOW means the button is pressed:
  if (buttonState == LOW) {

    motorDirection = (motorDirection == LOW) ? HIGH : LOW;
    digitalWrite(dirPin, motorDirection);
    Serial.print(motorDirection);
    delay(20);


    count = 0;
    while(count!=finished){
      digitalWrite(stepPin, HIGH); 
      delayMicroseconds(175); 
      digitalWrite(stepPin, LOW); 
      delayMicroseconds(175);
      count ++;
    }

    motorDirection = (motorDirection == LOW) ? HIGH : LOW;
    digitalWrite(dirPin, motorDirection);
    Serial.print(motorDirection);
    delay(20);

  } else {
    // Step the motor continuously (faster pulse rate for 1/16 microstepping)
    digitalWrite(stepPin, HIGH); 
    delayMicroseconds(175); 
    digitalWrite(stepPin, LOW); 
    delayMicroseconds(175);
  }
  delayMicroseconds(50); // Small delay to prevent serial monitor flooding and bounce

}
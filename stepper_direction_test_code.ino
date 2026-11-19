//v1 motor direction test
 
const int stepPin = 27; 
const int dirPin = 14; 

int motorDirection = HIGH;   


void setup() {
  Serial.begin(9600);
  // Enable the internal pull-up resistor:
  pinMode(stepPin, OUTPUT); 
  pinMode(dirPin, OUTPUT);

  digitalWrite(dirPin, motorDirection);
  
}

void loop() {
  // Step the motor continuously (faster pulse rate for 1/16 microstepping)
  digitalWrite(stepPin, HIGH); 
  delayMicroseconds(1000); 
  digitalWrite(stepPin, LOW); 
  delayMicroseconds(1000);
  
  delayMicroseconds(50); // Small delay to prevent serial monitor flooding and bounce


}
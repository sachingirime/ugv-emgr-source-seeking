const int signalPin = 2; // Digital pin connected to the signal wire (use a digital pin for pulseIn)

const float radius = 0.0325; // Radius of the fan in meters (3.25 cm = 0.0325 m)

const float pi = 3.14159265358979323846; // Value of pi

const int winddir = A5;

const float calibration_factor = 0.55; // Initial conversion factor (to be adjusted based on calibration)

int sensorPin = A0;    // Analog input pin connected to VRL (VOUT)

float sensorValue;     // Variable to store the value from the sensor

float RL = 1000.0;     // Load resistor value in ohms (1kΩ)

float Vc = 5.0;        // Circuit voltage in volts

float Rs;              // Sensor resistance

float ppm;             // Gas concentration in ppm







void setup() {

  // Initialize serial communication at 9600 bits per second

  Serial.begin(9600);

  pinMode(signalPin, INPUT);

}










void loop() {

  // Measure the time the signal is HIGH

  unsigned long highTime = pulseIn(signalPin, HIGH);

  // Measure the time the signal is LOW

  unsigned long lowTime = pulseIn(signalPin, LOW);

 

  // Calculate the period in microseconds

  unsigned long period = highTime + lowTime;

  sensorValue = analogRead(sensorPin);







  float frequency = 0;

  float angularVelocity = 0;

  float linearVelocity = 0;

    // Convert the analog reading to voltage

  float Vout = sensorValue * (Vc / 1023.0);

 

  // Calculate the sensor resistance Rs

  Rs = (Vc * RL / Vout) - RL;







  // Calculate the gas concentration (ppm) based on Rs

  // The relationship between Rs and ppm is typically logarithmic, but we use

  // a simplified approximation for this example.

  // PPM calculation based on sensitivity characteristics

  // This is an approximate formula; for exact conversion, you may need a

  // more detailed calibration curve provided by the manufacturer.

 

  ppm = pow(10, (log10(Rs / RL) - 0.5) / -0.3); // Example calculation

 

  // Print the results

  Serial.print("Vout: ");

  Serial.println(Vout);







  Serial.print(ppm);

  Serial.println(" ppm");







  if (period > 0) {

    frequency = 1000000.0 / period; // Frequency in Hz

    angularVelocity = 2 * pi * frequency; // Angular velocity in rad/s

    linearVelocity = angularVelocity * radius * calibration_factor; // Linear velocity in m/s with calibration factor

  }










  // Print the frequency, angular velocity, and linear velocity to the Serial Monitor

  // Serial.print("Frequency: ");

  // Serial.print(frequency);

  // Serial.print(" Hz, Angular Velocity: ");

  // Serial.print(angularVelocity);

  // Serial.print(" rad/s, Linear Velocity: ");

  Serial.print("Wind Speed ");

  Serial.print(linearVelocity);

  Serial.println(" m/s");










  // Add a small delay to avoid flooding the Serial Monitor

  delay(200);

 

  // Wind Direction

  int sensorValue = analogRead(A0);  // Read the analog input from pin A0

  int windvalue = analogRead(A5);

  int windDirection = map(windvalue, 0, 1023, 0, 360);  // Map the value to the 0-360 degree range










  // Serial.print("Analog Value: ");

  // Serial.print(sensorValue);

  Serial.print(" -> Wind Direction: ");

  Serial.print(windDirection);

  Serial.println(" degrees");










  delay(200);  // Wait for 1 second before the next reading

}

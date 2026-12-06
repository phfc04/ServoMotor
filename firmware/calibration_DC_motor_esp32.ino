
#define IN1 18
#define IN2 19
#define SENSOR 34

long Ts=10; //ms
long currentTime=0;
long previousTime=0;


// --- Global Variables ---
const int NUM_SAMPLES = 500;

// Array to store the sensor readings
long readings[NUM_SAMPLES];
// The index of the current reading in the array
int readIndex = 0;
// The running sum of the readings
long total = 0;
// The calculated average
int average = 0;


volatile int valMin=845; // 0deg
volatile int valMed=2112; //90deg
volatile int valMax=3910; // 180deg

void setup() {
  // put your setup code here, to run once:
  pinMode(IN1,OUTPUT);
  pinMode(IN2,OUTPUT);
  pinMode(SENSOR,INPUT);

  //analogReadResolution(12);
  
  //start with motor off
  analogWrite(IN1,0);
  analogWrite(IN2,0);

  Serial.begin(115200);

  previousTime=millis();

  // Initialize all readings in the array to 0
  for (int i = 0; i < NUM_SAMPLES; i++) {
    readings[i] = 0;
  }

}

const int duty_min=-255;
const int duty_max=255;

volatile int runFlag=0;
volatile int duty=0;

volatile double y=0.0;
volatile double alpha=1.0;

int dir=1;

void loop() {


  if (Serial.available() > 0) {

    // read the incoming byte:

    String cmd = Serial.readStringUntil('\n');

    if (cmd.charAt(0)=='1') runFlag=1; //received one
    if (cmd.charAt(0)=='0') stop(); //received zero
    
    
    if (cmd.charAt(0)=='m' && cmd.charAt(1)==',') {
        valMin=cmd.substring(2).toInt();
    } 
    if (cmd.charAt(0)=='M' && cmd.charAt(1)==',') {
        valMax=cmd.substring(2).toInt();
    } 
    if (cmd.charAt(0)=='c' && cmd.charAt(1)==',') {
        valMed=cmd.substring(2).toInt();
    } 


    if (cmd.charAt(0)=='u' && cmd.charAt(1)==',') {
        duty=cmd.substring(2).toInt();
    } 


  }


  currentTime=millis();
  if (currentTime-previousTime>=Ts) { //update sensor
  previousTime=currentTime;
  sampling();
}

}


void sampling(){
  long readVal=analogRead(SENSOR);
  double angle=mapSensor(readVal);
  y=angle*alpha+(1-alpha)*y;

  // Subtract the oldest reading from the total
  total = total - readings[readIndex];

  // Read from the sensor and store it in the array, overwriting the oldest value
  readings[readIndex] = readVal;

  total = total + readings[readIndex];

  // This wraps around back to 0 when it reaches NUM_SAMPLES
  readIndex = (readIndex + 1) % NUM_SAMPLES;

  // Calculate the average ---
  average = total / NUM_SAMPLES;


  setPwm(duty);

  //  Print the results ---
  Serial.print("RAW: ");
  Serial.print(readVal);  
  Serial.print(" AVG: ");
  Serial.print(average);
  Serial.print(" valMin: ");
  Serial.print(valMin);
  Serial.print(" valMed: ");
  Serial.print(valMed);
  Serial.print(" valMax: ");
  Serial.print(valMax);
  Serial.print(" angle: ");
  Serial.print(angle);
  Serial.print(" duty: ");
  Serial.println(duty);
}

void setPwm(double u) {
  duty=constrain(u,duty_min,duty_max);

  if (duty>0) {
    if (y<=180.0){
      runRight(duty);
    }else {
      runLeft(-duty);
    }
  }else {
    if (y>=0.0) {
      runLeft(duty);
    }else {
      runRight(-duty);
    }
  }
}

void stop() {
    duty=0;
    runFlag=0;
    analogWrite(IN1,0);
    analogWrite(IN2,0);
}

void runLeft(int duty) {
    dir=-1;
    analogWrite(IN2, -duty);
    analogWrite(IN1,0);
}

void runRight(int duty) {
    dir=1;
    analogWrite(IN1, duty);
    analogWrite(IN2,0);
}


double mapSensor(long readVal) {
  if (readVal <= valMed)
    return 90.0/(valMed-valMin)*((double)readVal-valMin);
  else
    return 90.0+90.0/(valMax-valMed)*((double)readVal-valMed);
}

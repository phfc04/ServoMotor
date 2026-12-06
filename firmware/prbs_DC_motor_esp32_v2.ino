#define SENSOR 34 //pino do de realimentação (A/D)
#define IN1 18 //pino PWM 
#define IN2 19 //pino PWM 
// Initial nonzero state (7 bits)
uint8_t lfsr = 0x54;  

volatile int duty=0; //duty cyle do PWM
const int duty_max=200; //amplitude maxima de output
const int duty_min=-200; //amplitude minima de output

void setup() {
  // put your setup code here, to run once:
  pinMode(SENSOR,INPUT); //define pino de entrada
  pinMode(IN1,OUTPUT); // define pino de saida
  pinMode(IN2,OUTPUT); // define pino de saida
  Serial.begin(115200); //inicializa porta serial
  analogWrite(IN1,duty); ///inicia com sinal de saida igual a zero (controle desligado)
  analogWrite(IN2,duty); ///inicia com sinal de saida igual a zero (controle desligado)
}

long Ts=10; //tempo de amostragem do sistema
volatile long currentTime=0;
volatile long previousTime=0;

long Ts_prbs=50; //tempo de amostragem do PRBS
volatile long previousTime_prbs=0;


volatile int runFlag=0; //flag que autoriza execução do controle (o=off; 1=on);

volatile int valMin=370; // 0deg
volatile int valMed=1705; //90deg
volatile int valMax=3064; // 180deg


void loop() {

  if (Serial.available() > 0) {
    // read the incoming byte:
    String cmd = Serial.readStringUntil('\n');

    if (cmd.charAt(0)=='1') runFlag=1; //received one
    if (cmd.charAt(0)=='0') runFlag=0; //received zero
    
    if (cmd.charAt(0)=='m' && cmd.charAt(1)==',') {
        valMin=cmd.substring(2).toInt();
    } 
    if (cmd.charAt(0)=='M' && cmd.charAt(1)==',') {
        valMax=cmd.substring(2).toInt();
    } 
    if (cmd.charAt(0)=='c' && cmd.charAt(1)==',') {
        valMed=cmd.substring(2).toInt();
    } 


  }

  currentTime=millis();
  if (currentTime-previousTime>=Ts) { //sample thread
    previousTime=currentTime;
    sampling();
   }
}


double alpha=1.0;
double y=0.0;
int dir=1;

void sampling() {
  int readVal=analogRead(SENSOR);
  double angle=mapSensor(readVal);
  y=angle*alpha+(1-alpha)*y;

  //controle
  if (runFlag==1){
    if (currentTime-previousTime_prbs>=Ts_prbs) {
      previousTime_prbs=currentTime;
     uint8_t bit  = ((lfsr >> 6) ^ (lfsr >> 5)) & 0x01;

    // Shift left by 1, insert new bit at LSB
    lfsr = (lfsr << 1) | bit;
  
    // Output the LSB as PRBS value (negado)
    if (lfsr & 0x01){
      duty=duty_max;
    }
    else {
      duty=duty_min;
    }
      setPwm(duty);
    }
  }
  else {
    stop();
  }
  Serial.print(currentTime);
  Serial.print(" ");
  Serial.print(duty);
  Serial.print(" ");
  Serial.println(y);
}

void setPwm(int duty) {
  duty=constrain(duty,duty_min,duty_max);
  if (duty>0) {
    if (y<=180){
      runRight(duty);
    }else {
      runLeft(-duty);
    }
  }else {
    if (y>=0) {
      runLeft(duty);
    }else {
      runRight(-duty);
    }
  }
}

void stop() {
    duty=0;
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

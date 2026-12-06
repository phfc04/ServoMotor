
#define IN1 19
#define IN2 18
#define SENSOR 34

long Ts=10; //ms
long currentTime=0;
long previousTime=0;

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
}

int runFlag=0;
int flagAntiWindup=0;
int duty=0;
const int duty_min=-255;
const int duty_max=255;
int dir=1;

volatile double setpoint=0.0;
volatile int valMin=781; // 0deg
volatile int valMed=2226; //90deg
volatile int valMax=3946; // 180deg

volatile double alpha=1.0;
volatile double Kp=0.0;
volatile double Ki=0.0;
volatile double Kd=0.0;
volatile double y=0.0;

volatile double err_min=3.0;
volatile int dead_zone=90;


void loop() {

  if (Serial.available() > 0) {

    // read the incoming byte:

    String cmd = Serial.readStringUntil('\n');

    if (cmd.charAt(0)=='1') runFlag=1; //received one
    if (cmd.charAt(0)=='0') runFlag=0; //received zero
    if (cmd.charAt(0)=='+') setpoint+=10.0; //incrementa setpoint 
    if (cmd.charAt(0)=='-') setpoint-=10.0; //decrementa setpoint 
    if (cmd.charAt(0)=='s' && cmd.charAt(1)==',') {
        setpoint=cmd.substring(2).toFloat();
      }
    if (cmd.charAt(0)=='P' && cmd.charAt(1)==',') {
        Kp=cmd.substring(2).toFloat();
      } 
    if (cmd.charAt(0)=='I' && cmd.charAt(1)==',') {
        Ki=cmd.substring(2).toFloat();
      }   
    if (cmd.charAt(0)=='D' && cmd.charAt(1)==',') {
        Kd=cmd.substring(2).toFloat();
      } 

    if (cmd.charAt(0)=='a' && cmd.charAt(1)==',') {
        alpha=cmd.substring(2).toFloat();
      } 

    if (cmd.charAt(0)=='w' && cmd.charAt(1)==',') {
        flagAntiWindup=cmd.substring(2).toInt();
    }   

    if (cmd.charAt(0)=='z' && cmd.charAt(1)==',') {
        dead_zone=cmd.substring(2).toInt();
    } 

    if (cmd.charAt(0)=='e' && cmd.charAt(1)==',') {
        err_min=cmd.substring(2).toFloat();
    } 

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
  if (currentTime-previousTime>=Ts) { //update sensor
  previousTime=currentTime;
  sampling();
}
}

double ui=0.0;
double err_prev=0.0;


void sampling(){
  long readVal=analogRead(SENSOR);
  double angle=mapSensor(readVal);
  y=angle*alpha+(1-alpha)*y;

  if (runFlag==1){
  ///control strategy
  double err=setpoint-y;
  double up=Kp*err;
  ui+=Ki*Ts/1000.0*(err+err_prev)/2.0; //tustin
    //anti-windup
    if (flagAntiWindup==1 && ui>duty_max){
      ui=duty_max;
    } else if (flagAntiWindup==1 && ui<duty_min) {
      ui=duty_min;
    }
    double ud=Kd/(Ts/1000.0)*(err-err_prev); //euler-backward
    err_prev=err;
    double u=up+ui+ud; //compute the PID control

    setPwm(u);
  }
  else {
    stop();
  }

  ///////////
  Serial.print(currentTime);
  Serial.print(" ");
  Serial.print(duty);
  Serial.print(" ");
  Serial.print(y);
  Serial.print(" ");
  Serial.println(setpoint);

}

void setPwm(double u) {
  duty=constrain(u,duty_min,duty_max);
  if (abs(duty)<dead_zone && abs(err_prev)>err_min) {duty=duty/abs(duty)*dead_zone+duty;}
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

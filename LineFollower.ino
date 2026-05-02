#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <QTRSensors.h>
#include <hcsr04.h>

//Oled Display Definition
#define SCREEN_WIDTH 128 // OLED display width, in pixels
#define SCREEN_HEIGHT 64 // OLED display height, in pixels
#define OLED_RESET     -1 // Reset pin # (or -1 if sharing Arduino reset pin)
#define SCREEN_ADDRESS 0x3C ///< See datasheet for Address; 0x3D for 128x64, 0x3C for 128x32
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

//Button Definition
const int upPin = 35;
const int downPin = 37;
const int selectPin = 39;
const int backPin = 41;

//QTR Sensor Definition
QTRSensors qtr;
const uint8_t sc = 12;
uint16_t sv[sc], svBackUp[sc],position;

//Tow TB6612FNG Driver Pin Definition
int pinPWMA = 5;
int pinAIN1 = 7;
int pinAIN2 = 9;
int pinSTBYA =16;
int pinPWMB = 4;
int pinBIN1 = 6;
int pinBIN2 = 8;
int pinSTBYB = 17;

//Constants to help remember the parameters
static boolean CW = 0;  //for motorDrive function
static boolean ACW = 1; //for motorDrive function
static boolean M1 = 0;  //for motorDrive, motorStop, motorBrake functions
static boolean M2 = 1;  //for motorDrive, motorStop, motorBrake functions


//Ultrasonic sensor definition
HCSR04 US1(10, 11, 20, 900);
HCSR04 US2(3, 2, 20, 900);
HCSR04 US3(12, 13, 20, 900);



//important variable definition
int v0=0,st=0,vr=0,vb=0,vbb=0,v1=0,v2=0,v3=0,v4=0,v5=0;
int temp=0,high=700,low=600,i;
byte whiteLine=0;

byte up=1,down=1,select=1,back=1;
String state="displayName", cursor="0";
byte running = 0;
byte caveEN=0,objectEN=0,lineEN=0,servoRotation=0;
int ang=0,dis=0,rad=0,error=0,path=1;
int noLineCount=0;
byte lastSeen;
int boxCount;
float x=0,y=0,z=0;
int moveCount=0;
byte crossFlag=0;
int rotSign=0;
byte whiteEN=0;
int nlLimit=0,mcLimit=0;

String sPath = "";
String L = "";
String R = "";
String tempSV = "";

int lastError = 0;
int baseSpeed = 100;
int maxSpeed = 255;
int shortMoveSpeed = 80;
int loopCount = 20;
int rotationSpeed = 200;
long long int integral = 0;
int lap = 1;
int stopOnBoxLimit = 25;

double kp = 0.07;
double kd = 0.25;
double ki = 0.00001;

int idx = 0;
int pos = 0;


int MAX_SIZE = 40;


void setup()
{
  Wire.begin();
  Serial.begin(9600); 
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();

  //Button pin modes
  pinMode(upPin, INPUT_PULLUP);
  pinMode(downPin, INPUT_PULLUP);
  pinMode(selectPin, INPUT_PULLUP);
  pinMode(backPin, INPUT_PULLUP);

  //Driver PIN Modes
  pinMode(pinPWMA, OUTPUT);
  pinMode(pinAIN1, OUTPUT);
  pinMode(pinAIN2, OUTPUT);
  pinMode(pinSTBYA, OUTPUT);
  pinMode(pinPWMB, OUTPUT);
  pinMode(pinBIN1, OUTPUT);
  pinMode(pinBIN2, OUTPUT);
  pinMode(pinSTBYB, OUTPUT);
 
  //QTR sensor pins
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){A0,A2,A4,A1,A3,A5,A8,A10,A12,A9,A11,A13},sc);

  // int minValues[sc] = {393, 356, 246, 271, 337, 253, 40, 39, 39, 42, 41, 60}; // Example min values
  // int maxValues[sc] = {929, 944, 920, 920, 926, 927, 858, 857, 869, 887, 887, 905}; // Example max values
  // qtr.calibrate();
  // for (int i = 0; i < sc; i++) {
  //   qtr.calibrationOn.minimum[i] = minValues[i];
  //   qtr.calibrationOn.maximum[i] = maxValues[i];
  // }

  
}




//************************************************ MAIN FUNCTION ********************************************************
void loop()
{
  // displayString("Loop");
  if(up==0 || down==0 || select==0 || back==0) delay(150), integral = 0;
  up = digitalRead(upPin);
  down = digitalRead(downPin);
  select = digitalRead(selectPin);
  back = digitalRead(backPin);


  if(running==1) {
    //black-white line change
    if(whiteEN==1)lineChange();
    
    if(caveEN==1 && onLine()==0 ){
      x=US1.distanceInMillimeters();
      y=US2.distanceInMillimeters();


      if(30<x && x<350 && 30<y && y<350)escapeCave();
    }

    //Read sensor value and convert to digital corresponding to line (black or white)
    qtr.readLineBlack(sv);
    
    for(int i = 0; i < 12; i++){
      svBackUp[i] = sv[i];
    }
    //For analog convert of IR sensor value
    if(whiteLine==0){
      for(int i=0 ;i<12; i++){
        sv[i]=(sv[i]>high);
      }
    }
    else if(whiteLine==1){
      for(int i=0 ;i<12; i++){
        sv[i]=(sv[i]<low);
      }
    }
    

    //Store the digital value in a string
    tempSV = "";
    for(int i = 0; i < 12; i++) tempSV += (sv[i]);
    L += (char)(sv[0] + '0');
    R += (char)(sv[11] + '0');

    if(L.length() > MAX_SIZE) L = L.substring(L.length() - MAX_SIZE, L.length());
    if(R.length() > MAX_SIZE) R = R.substring(R.length() - MAX_SIZE, R.length());



    followLine();


    //user intarupt to stop running imediately
    if(back==0){running=0; state = "run"; motorsStandby();}
  }
  else if(running==0){
    integral = 0;
    if (state == "displayName")displayName();
    else if(state=="home")home();
    else if(state== "lfrMenu")lfrMenu();
    else if(state=="run")run();
    else if(state=="inputString")inputString();
    else if(state=="Speed") speed();    
  }
}

void readLine(){
  //Read sensor value and convert to digital corresponding to line (black or white)
    qtr.readLineBlack(sv);
    
    for(int i = 0; i < 12; i++){
      svBackUp[i] = sv[i];
    }
    //For analog convert of IR sensor value
    if(whiteLine==0){
      for(int i=0 ;i<12; i++){
        sv[i]=(sv[i]>high);
      }
    }
    else if(whiteLine==1){
      for(int i=0 ;i<12; i++){
        sv[i]=(sv[i]<low);
      }
    }
    

    //Store the digital value in a string
    tempSV = "";
    for(int i = 0; i < 12; i++) tempSV += (sv[i]);
}

//**************************************************** CAVE *************************************************************

bool radCnt = 0;

void escapeCave(){
  int xError=0,yError=0;    
    rad=(x+y)/2;
  
  while(1){
      // x=US1.distanceInMillimeters();
      y=US2.distanceInMillimeters();

        xError=(rad-x);
        yError=(rad-y);

        // if(xError<0) xError = -xError;
        if(yError<0) yError = -yError;


        if(y == -1 || y > 3 * rad){
          md(M1, CW, 45);
          md(M2, CW, 100);
        }
        // else if(x < rad){
        //     if(xError<5)      {md(M1,CW,70);md(M2,CW,70);}
        //   else if(xError<10)  {md(M1,CW,60);md(M2,CW,70);}
        //   else if(xError<15)  {md(M1,CW,50);md(M2,CW,70);}
        //   else if(xError<20)  {md(M1,CW,40);md(M2,CW,70);}
        //   else if(xError<200) {md(M1,CW,30);md(M2,CW,70);}
        // }
        else if(y < rad){
               if(yError<5)   {md(M1,CW,150);md(M2,CW,130);}
          else if(yError<10)   {md(M1,CW,150);md(M2,CW,120);}
          else if(yError<15)  {md(M1,CW,150);md(M2,CW,110);}
          else if(yError<20)  {md(M1,CW,150);md(M2,CW,100);}
          else if(yError<200) {md(M1,CW,150);md(M2,CW,90);}
        }
        // else if(x > rad && x < 2 * rad){
        //        if(xError<5)   {md(M1,CW,70);md(M2,CW,70);}
        //   else if(xError<10)   {md(M1,CW,70);md(M2,CW,60);}
        //   else if(xError<15)  {md(M1,CW,70);md(M2,CW,50);}
        //   else if(xError<20)  {md(M1,CW,70);md(M2,CW,40);}
        //   else if(xError<200) {md(M1,CW,70);md(M2,CW,30);}
        // }
        else if(y > rad && y < 2 * rad){
            if(yError<5)      {md(M1,CW,130);md(M2,CW,150);}
          else if(yError<10)  {md(M1,CW,120);md(M2,CW,150);}
          else if(yError<15)  {md(M1,CW,110);md(M2,CW,150);}
          else if(yError<20)  {md(M1,CW,100);md(M2,CW,150);}
          else if(yError<200) {md(M1,CW,90);md(M2,CW,150);}
        }
        
    qtr.readLineBlack(sv);
    for(int i = 0; i < 12; i++){
      svBackUp[i] = sv[i];
    }
    //for analog convert
    if(whiteLine==0){
    for(int i=0 ;i<12; i++){
      sv[i]=(sv[i]>high);
      }
    }
    else if(whiteLine==1){
      for(int i=0 ;i<12; i++){
      sv[i]=(sv[i]<low);
      }
    }
    if(onLine()==1)break;
  }
}


//***************************************************** LINE ************************************************************
void followLine(){
  if(idx < sPath.length()){
    stringFollow(idx);
  }
  else priority();

  stopOnBox();
}
String printString = "";
//Follow line on priority base
void priority(){
  // displayString("priority");
  bool stopBox = false;
  if(rotSign == 1){
    if(comp(tempSV, "1????1??????") || comp(tempSV, "1?????1?????")){
      if(comp(tempSV, "111111111111")) stopBox = true;
      shortMove();
      readLine();
      if(stopBox && comp(tempSV, "111111111111")) {
        // motorBrake();
        // displayString("STOP");
        // delay(1000);
        lap--;
        boxCount = -200;
        if(lap <= 0){
          running=0;
          state = "run";
          motorBrake();
          for(int i=0;i<12;i++)sv[i]=0;
          crossFlag=0;
          moveCount=0;
          
          // displayString("STOP");
          return;
        }
      }
      if(caveEN==1 && onLine()==0 ){
        x=US1.distanceInMillimeters();
        y=US2.distanceInMillimeters();


        if(30<x && x<350 && 30<y && y<350)
        {
          escapeCave();
          L = "";
          R = "";
        }

      }
        leftRotate();
    }
  }
  else if(rotSign == 2){
    bool stopBox = false;
    if(comp(tempSV, "?????1?????1") || comp(tempSV, "??????1????1")){
      if(comp(tempSV, "111111111111")) stopBox = true;
      shortMove();
      readLine();
      if(stopBox && comp(tempSV, "111111111111")) {
        
        lap--;
        boxCount = -200;
        if(lap <= 0){
          running=0;
          state = "run";
          motorBrake();
          for(int i=0;i<12;i++)sv[i]=0;
          crossFlag=0;
          moveCount=0;
          return;
        }
      }
      if(caveEN==1 && onLine()==0 ){
        x=US1.distanceInMillimeters();
        y=US2.distanceInMillimeters();


        if(30<x && x<350 && 30<y && y<350)
        {
          escapeCave();
          L = "";
          R = "";
        }

      }
      rightRotate();
    }
  }
  // count line for multiline node to make decision
  // if(cntLine() == 2){
  //   md(M1, CW, 250);
  //   md(M2, CW, 250);
  // }
  // else 
  if(onLine()) pid();// displayString("pid");
  else{
    if(comp(tempSV, "111111111111")) stopBox = true;
    // displayString("pid Else");
    // shortSeek();
    bool toMoveLeft = false;
    bool toMoveRight = false;
    for(int i = MAX_SIZE - 1; i >= 0; i--){
      if(L[i] == '1') {toMoveLeft = true; break;}
      else if(R[i] == '1') {toMoveRight = true; break;}
    }

    if(!(toMoveLeft || toMoveRight)){
      // displayString("shortSeek");
      
      shortSeek();
    }
    else shortMove();

    // readLine();
    // if(stopBox && comp(tempSV, "111111111111")) {
    //   lap--;
    //   boxCount = -200;
    //   if(lap <= 0){
    //     running=0;
    //     state = "run";
    //     motorBrake();
    //     for(int i=0;i<12;i++)sv[i]=0;
    //     crossFlag=0;
    //     moveCount=0;
    //     return;
    //   }
    // }

    if(caveEN==1 && onLine()==0 ){
        x=US1.distanceInMillimeters();
        y=US2.distanceInMillimeters();


        if(30<x && x<350 && 30<y && y<350)
        {
          escapeCave();
          L = "";
          R = "";
        }

      }
    // for(int i = MAX_SIZE - 1; i >= 0; i--){
    //   if(L[i] == '1') {leftRotate(); break;}
    //   else if(R[i] == '1') {rightRotate(); break;}
    // }
    if(toMoveLeft) leftRotate();
    else if(toMoveRight) rightRotate(); 
  }
}

//Follow line for user input string direction
void stringFollow(int pos){
  if(sPath[idx] == '1' && (comp(tempSV, "1????1??????") || comp(tempSV, "1?????1?????") || comp(tempSV, "1???1???????") || comp(tempSV, "1??????1????"))){
    // displayString("Left");
    shortMove();
    leftRotate();
    idx++;
  }
  else if(sPath[idx] == '2' && (comp(tempSV, "?????1?????1") || comp(tempSV, "??????1????1") || comp(tempSV, "????1??????1") || comp(tempSV, "???????1???1"))){
    // displayString("Right");
    shortMove();
    rightRotate();
    idx++;
  }
  else if(sPath[idx] == '3' && (comp(tempSV, "1????1??????") || comp(tempSV, "1?????1?????") || comp(tempSV, "1???1???????") || comp(tempSV, "1??????1????") || comp(tempSV, "?????1?????1") || comp(tempSV, "??????1????1") || comp(tempSV, "????1??????1") || comp(tempSV, "???????1???1") || comp(tempSV, "1?????1????1") || comp(tempSV, "1????1?????1"))){
    // displayString("Front");
    shortMove();
    idx++;
  }

  if(onLine()) pid();
}

//Follow by PID algorithm
// int lastError = 0;

// int baseSpeed = 100;
// int maxSpeed = 255;
void pid()
{
    // printDigital();
    long long int weightedSum = 0;
    long long int numberOfSensors = 0;
    for (int i = 0; i < 12; i++)
    {
        // if (svBackUp[i] < high)
        //     continue;
        long long int x = i * sv[i];
        weightedSum += x;
        numberOfSensors += sv[i];
    }
    int midPosition = 5500;
    int position = (1.0 * weightedSum / numberOfSensors) * 1000.0;
    
    int error = position - midPosition;
    // displayString(String((int)integral));
    integral += error;
    int speed = kp * error + kd * (error - lastError) + ki * integral;
    // delay(500);
    int m1Speed = 0, m2Speed = 0;
    if(error >= 0){
        m2Speed = maxSpeed;
        m1Speed = maxSpeed - speed;
    }
    else{
        m1Speed = maxSpeed;
        m2Speed = maxSpeed + speed;
    }
    if(abs(error) <= 10) integral = 0;

    // int m1Speed = baseSpeed - speed, m2Speed = baseSpeed + speed;
    // m1Speed += (100 - abs(speed));
    // m2Speed += (100 - abs(speed));

    // println(position);
    // print(m2Speed);
    // print(" ");
    // println(m1Speed);
    if (m1Speed < 0)
        m1Speed = 0;
    if (m2Speed < 0)
        m2Speed = 0;
    if (m1Speed > maxSpeed)
        m1Speed = maxSpeed;
    if (m2Speed > maxSpeed)
        m2Speed = maxSpeed;
    md(M2, CW, m2Speed);
    md(M1, CW, m1Speed);
    lastError = error;
}

//*** Count Number of line (Zebra Crossing) ***
int cntLine(){
  int cnt = (sv[0]) ? 2: 0;
  cnt += (sv[11]) ? 1: 0;
  for(int i = 1; i < 12; i++){
    if(sv[i] != sv[i - 1]) cnt++;
  }
  return cnt / 2;
}

//*** Move and Rotation ***
void shortMove(){
  motorBrake();
  int i = 0;
  while(i < loopCount){
    md(M1, CW, shortMoveSpeed);
    md(M2, CW, shortMoveSpeed);
    i++;
    delay(10);
  }
}

void shortSeek(){
  motorBrake();
  md(M1, CW, shortMoveSpeed);
  md(M2, CW, shortMoveSpeed);
}

void leftRotate(){
  bool flag = false;
  while(1){

    // if(whiteEN==1)lineChange();
    qtr.readLineBlack(sv);
    for(int i = 0; i < 12; i++){
      svBackUp[i] = sv[i];
    }
    if(whiteLine==0){
    for(int i=0 ;i<12; i++){
      sv[i]=(sv[i]>high);
      }
    }
    else if(whiteLine==1){
      for(int i=0 ;i<12; i++){
      sv[i]=(sv[i]<low);
      }
    }
    md(M1,CW,rotationSpeed);md(M2,ACW,rotationSpeed);
    if(sv[0]){flag = true;}
    if(flag && (sv[4] || sv[5])){
      motorBrake();
      break;
    }
  }
}


void rightRotate(){
  bool flag = false;
  while(1){

    qtr.readLineBlack(sv);
    for(int i = 0; i < 12; i++){
      svBackUp[i] = sv[i];
    }
    if(whiteLine==0){
    for(int i=0 ;i<12; i++){
      sv[i]=(sv[i]>high);
      }
    }
    else if(whiteLine==1){
      for(int i=0 ;i<12; i++){
      sv[i]=(sv[i]<low);
      }
    }
    // if(whiteEN==1)lineChange(); `
    md(M1,ACW,rotationSpeed);md(M2,CW,rotationSpeed);
    if(sv[11]){flag = true;}
    if(flag && (sv[7] || sv[6])){
      motorBrake();
      break;
    }
  }
}




//*** Line and Box ***

void calibration(){
  delay(500);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  for ( i = 0; i < 60; i++)
  {
    if(i<30)
    {
    md(M1,CW,60);
    md(M2,CW,60);
    }else
    {
    md(M1,ACW,60);
    md(M2,ACW,60);
    }
    qtr.calibrate();
  }
  motorsStandby();
  digitalWrite(LED_BUILTIN, LOW);
  // for (uint8_t i = 0; i < sc; i++) {
  //     Serial.print("Sensor ");
  //     Serial.print(i);
  //     Serial.print(": min = ");
  //     Serial.print(qtr.calibrationOn.minimum[i]);
  //     Serial.print(", max = ");
  //     Serial.println(qtr.calibrationOn.maximum[i]);
  //   }
  delay(500);


}


void stopOnBox(){
  // displayString("Stop On Box");
  if(sv[0] && sv[1] && sv[2] && sv[3] && sv[4] && sv[5] && sv[6] && sv[7] && sv[8] && sv[9] && sv[10] && sv[11]) boxCount++;
  else boxCount=0;

  if(boxCount>=stopOnBoxLimit){
    lap--;
    boxCount = -200;
    if(lap <= 0){
      running=0;
      state = "run";
      motorBrake();
      for(int i=0;i<12;i++)sv[i]=0;
      crossFlag=0;
      moveCount=0;
    }
  }
}

void lineChange(){
  //interchange black-white line
  if(sv[0] && sv[1] && sv[2] && sv[3] && ((!sv[4] && !sv[5]) || (!sv[5] && !sv[6]) || (!sv[6] && !sv[7])) && sv[8] && sv[9] && sv[10] && sv[11]) whiteLine ^= 1;//toggle the value

}


int onLine(){
  for(int i=0;i<12;i++){
    if(sv[i])
    return 1;
  }return 0;
}




//****************************************************** DISPLAY *******************************************************
void displayString(String s){
  display.clearDisplay();
  display.setTextColor(WHITE);
  display.setTextSize(2);
  display.setCursor(10, 10);
  display.print(s);
  display.display();

}

void displayName(){
  display.clearDisplay();
  display.setTextColor(WHITE);
  display.setTextSize(1);
  display.setCursor(30,25);
  display.print("Developed by");
  display.setCursor(20,40);
  display.print("Durbar Robotics");
  display.display();

  if (select == 0) state="home";
}

void home(){
  display.clearDisplay();
  display.setTextColor(WHITE);
       if(down==0 && cursor=="lfr")cursor="cave";
  else if(up==0 && cursor=="cave")cursor="lfr";
  else if(up==0)cursor="lfr";
  else if(down==0)cursor="lfr";

  if(cursor=="lfr") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,0);
  display.print("LFR");

  if(cursor=="cave") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,17);
  display.print("Cave");
  display.display();

  if(cursor=="lfr" && select==0)state="lfrMenu", caveEN=0;
  if(cursor=="cave" && select==0)state="lfrMenu",caveEN=1;

  if(back==0) state="displayName";
}

void lfrMenu(){
  display.clearDisplay();
  display.setTextColor(WHITE);
       if(down==0 && cursor=="calibrate")cursor="black";
  else if(down==0 && cursor=="black")cursor="blackWhite";
  else if(up==0 && cursor=="black")cursor="calibrate";
  else if(up==0 && cursor=="blackWhite")cursor="black";
  else if(up==0)cursor="calibrate";
  else if(down==0)cursor="calibrate";

  if(cursor=="calibrate") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,0);
  display.print("Calibrate");

  if(cursor=="black") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,17);
  display.print("black");
  
  if(cursor=="blackWhite") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,34);
  display.print("blackWhite");
  display.display();
  
  if(cursor=="calibrate" && select==0)calibration();
  else if(cursor=="black" && select==0) {whiteEN=0;whiteLine=0;state="Speed";}
  else if(cursor=="blackWhite" && select==0) {whiteEN=1;state="Speed";}

  if(back==0) state="home";
}

void run(){
  display.clearDisplay();
  display.setTextColor(WHITE);
       if(down==0 && cursor=="Front")cursor="Left";
  else if(down==0 && cursor=="Left")cursor="Right";
  else if(down==0 && cursor=="Right")cursor="String";
  else if(down==0 && cursor=="String")cursor="Speed";
  else if(up==0 && cursor=="Left")cursor="Front";
  else if(up==0 && cursor=="Right")cursor="Left";
  else if(up==0 && cursor=="String")cursor="Right";
  else if(up==0 && cursor=="Speed")cursor="String";
  else if(up==0)cursor="Front";
  else if(down==0)cursor="Front";

  if(cursor=="Front") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,0);
  display.print("Front");

  if(cursor=="Left") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,17);
  display.print("Left");

  if(cursor=="Right") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,34);
  display.print("Right");
  
  if(cursor=="String") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,51);
  display.print("String");

  if(cursor=="Speed") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(60,0);
  display.print("Speed");
  display.display();

  if(cursor == "Front" && select == 0) state = "Front", rotSign = 3, running = 1, idx = 0;
  if(cursor == "Left" && select == 0) state = "Left", rotSign = 1, running = 1, idx = 0;
  if(cursor == "Right" && select == 0) state = "Right", rotSign = 2, running = 1, idx = 0;
  if(cursor == "String" && select == 0) state = "inputString", idx = 0;
  if(cursor == "Speed" && select == 0) state = "Speed";
  
  if(back == 0) state = "Speed";
}

void inputString(){
      display.clearDisplay();
      display.setTextColor(WHITE);
      display.setCursor(0, 0);
      display.print(sPath);
      display.display();
    if(up == 0){
      char ch = sPath[sPath.length() - 1];
      ch -= '0';
      ch %= 4;
      ch++;
      ch += '0';
      sPath[sPath.length() - 1] = ch;
      display.clearDisplay();
      display.setTextColor(WHITE);
      display.setCursor(0, 0);
      display.print(sPath);
      display.display();
      delay(100);
    }
    if(select == 0){
      sPath += "1";
    }
    if(down == 0){
      sPath = sPath.substring(0, sPath.length() - 1);
    }
    if(back == 0){
      state = "run";
    }
}

void speed(){
  display.clearDisplay();
  display.setTextColor(WHITE);
       if(down==0 && cursor=="speed1")cursor="speed2";
  else if(down==0 && cursor=="speed2")cursor="speed3";
  else if(down==0 && cursor=="speed3")cursor="speed4";
  else if(up==0 && cursor=="speed2")cursor="speed1";
  else if(up==0 && cursor=="speed3")cursor="speed2";
  else if(up==0 && cursor=="speed4")cursor="speed3";
  else if(up==0)cursor="speed1";
  else if(down==0)cursor="speed1";

  if(cursor=="speed1") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,0);
  display.print("Speed1");

  if(cursor=="speed2") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,17);
  display.print("Speed2");

  if(cursor=="speed3") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,34);
  display.print("Speed3");
  
  if(cursor=="speed4") display.setTextSize(2);else display.setTextSize(1);
  display.setCursor(0,51);
  display.print("Speed4");
  display.display();

       if(cursor=="speed1" && select==0){state="run"; kp = 0.04; kd = 0.25; ki = 0.00001; maxSpeed = 120; rotationSpeed = 80; shortMoveSpeed = 100; loopCount = 18; stopOnBoxLimit = 50;MAX_SIZE = 50;}
  else if(cursor=="speed2" && select==0){state="run"; kp = 0.06; kd = 0.25; ki = 0.00001; maxSpeed = 150; rotationSpeed = 100; shortMoveSpeed = 120; loopCount = 15; stopOnBoxLimit = 40;MAX_SIZE = 35;}
  else if(cursor=="speed3" && select==0){state="run"; kp = 0.065; kd = 0.25; ki = 0.00001; maxSpeed = 200; rotationSpeed = 120; shortMoveSpeed = 130; loopCount = 14; stopOnBoxLimit = 30;MAX_SIZE = 30;}
  else if(cursor=="speed4" && select==0){state="run"; kp = 0.07; kd = 0.25; ki = 0.00001; maxSpeed = 255; rotationSpeed = 100; shortMoveSpeed = 100; loopCount = 10; stopOnBoxLimit = 23;MAX_SIZE = 25;}

  if(back==0 ) state="lfrMenu";
}




//*************************************************** String Compare ****************************************************
String conF(String given){
  while(given.length() < 12){
    given += "?";
  }
  return given;
}
String conB(String given){
  while(given.length() < 12){
    given = "?" + given;
  }
  return given;
}
bool comp(String SV, String given){
  bool flag = true;
  for(int i = 0; i < 12; i++){
    if(given[i] == '?') continue;
    if(SV[i] != given[i])
    {
      flag = false;
    }
  }
  return flag;
}




//**************************************************** MOTOR ************************************************************

void md(boolean motorNumber, boolean motorDirection, int motorSpeed)
{
  boolean pinIn1;  //Relates to AIN1 or BIN1 (depending on the motor number specified)
  if (motorDirection == CW)
    pinIn1 = HIGH;
  else
    pinIn1 = LOW;

//Select the motor to turn, and set the direction and the speed
  if(motorNumber == M1)
  {
    digitalWrite(pinAIN1, pinIn1);
    digitalWrite(pinAIN2, !pinIn1);  //This is the opposite of the AIN1
    analogWrite(pinPWMA, motorSpeed);
  }
  else
  {
    digitalWrite(pinBIN1, pinIn1);
    digitalWrite(pinBIN2, !pinIn1);  //This is the opposite of the BIN1
    analogWrite(pinPWMB, motorSpeed);
  }
   
//Finally , make sure STBY is disabled - pull it HIGH
  digitalWrite(pinSTBYA, HIGH);
  digitalWrite(pinSTBYB,HIGH);

}

void motorBrake()
{
/*
This "Short Brake"s the specified motor, by setting speed to zero
*/
    analogWrite(pinPWMA, 0);
    analogWrite(pinPWMB, 0);
}

void motorStop(boolean motorNumber)
{
  /*
  This stops the specified motor by setting both IN pins to LOW
  */
  if (motorNumber == M1) {
    digitalWrite(pinAIN1, LOW);
    digitalWrite(pinAIN2, LOW);
  }
  else
  {
    digitalWrite(pinBIN1, LOW);
    digitalWrite(pinBIN2, LOW);
  } 
}

void motorsStandby()
{
  /*
  This puts the motors into Standby Mode
  */
  digitalWrite(pinSTBYA, LOW);
  digitalWrite(pinSTBYB,LOW);
}

void avoidObject(){

}


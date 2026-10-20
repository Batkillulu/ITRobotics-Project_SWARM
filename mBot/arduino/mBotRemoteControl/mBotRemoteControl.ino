#include <Arduino.h>
#include <Wire.h>
#include <SoftwareSerial.h>
#include <MeMCore.h>

#define SERIAL_BUFFER_SIZE 52 

// robot characteristics
double _wheelDiameter = 6.0; //cm
double _distanceBetweenWheels = 11.5; //cm

// declare motors
MeDCMotor _leftMotor(9);
MeDCMotor _rightMotor(10);

// declare gyro
MeGyro _gyro;
// position, baseline...
double _Kp_angle = -5.0;
double _thetaCurrent = 0.0;
double _thetaBaseline = 0.0;
double _errorAngle = 0.0; // in deg
double _errorAngleThreshold = 1.0; // in deg

// declare HID communication
long _baudrate = 115200;
char _serialBuffer[SERIAL_BUFFER_SIZE];
char _serialNewCharRead;
boolean _isSerialAvailable = false;
boolean _isNewBufferInProgress = false;
unsigned char _serialPreviousCharRead = 0;
byte _serialBufferCurrentIndex = 0;
byte _serialBufferLen;
uint8_t _commandIndex = 0;

void moveRobot(int leftMotorSpeed, int rightMotorSpeed) //, int duration)
{
  // crop wheel speed
  if (leftMotorSpeed > 250)
    leftMotorSpeed = 250;
   if (leftMotorSpeed < -250)
    leftMotorSpeed = -250;
  if (rightMotorSpeed > 250)
    rightMotorSpeed = 250;
  if (rightMotorSpeed < -250)
    rightMotorSpeed = -250;

  _leftMotor.run((9)==M1?-(leftMotorSpeed):(leftMotorSpeed));
  _rightMotor.run((10)==M1?-(rightMotorSpeed):(rightMotorSpeed));
}

void stopRobot()
{
  moveRobot(0, 0);
}

void setRobotAngle(double angle)
{
  _gyro.update();
  _thetaCurrent = _gyro.getAngleZ() - _thetaBaseline;
  _errorAngle = angle - _thetaCurrent;
    
  while (abs(_errorAngle) > _errorAngleThreshold)
  {
    // determine the command (proportionnal controller) i.e. angular velocity
    double v = 0.0;
    double w = _Kp_angle * _errorAngle;
    
    // compute the command
    double leftWheelSpeed  =  v / (_wheelDiameter/2) - _distanceBetweenWheels * w / (_wheelDiameter) ;
    double rightWheelSpeed  = v / (_wheelDiameter/2) + _distanceBetweenWheels * w / (_wheelDiameter) ;
    
    // send the commands
    moveRobot(rightWheelSpeed, leftWheelSpeed);

    // retrieve new values from gyro
    _gyro.update();
    
    // get the theta angle (Rz)
    _thetaCurrent = _gyro.getAngleZ() - _thetaBaseline;
    _errorAngle = angle - _thetaCurrent;
  }    
}

float normVector(float u, float v)
{
  return sqrt(u*u+v*v);
}

float scalarProduct(float u1, float v1, float u2, float v2)
{
  return u1*u2+v1*v2;
}

float getVectorAngle(float u1, float v1, float u2, float v2)
{
  float referenceVectorNorm = normVector(u1, v1);
  float targetVectorNorm = normVector(u2, v2);
  float angle = acos( scalarProduct(u1, v1, u2, v2) / (referenceVectorNorm*targetVectorNorm) ) / M_PI * 180.0f;
  return angle;
}

float getVectorAngleSign(float u1, float v1, float u2, float v2)
{
  float angleSign = u1*v2 - u2*v1;
  return angleSign;
}

void moveRobotToPosition(float xInitialPosition, float yInitialPosition, float xTargetPosition, float yTargetPosition)
{
  // determines the target vector coordinates
  float uTargetVector = xTargetPosition - xInitialPosition;
  float vTargetVector = yTargetPosition - yInitialPosition;

  // specifies the reference vector coordinates
  float uReferenceVector = 0.0f;
  float vReferenceVector = 1.0f;

  // determines the target angle
  float targetAngle = getVectorAngle(uReferenceVector, vReferenceVector, uTargetVector, vTargetVector);

  // determines its sign
  float targetAngleSign = getVectorAngleSign(uReferenceVector, vReferenceVector, uTargetVector, vTargetVector);
  if (targetAngleSign < 0)
    targetAngle *= -1;
  
  // orients the robot
  setRobotAngle(targetAngle);

  moveRobot(200, 200);
  delay(1000);
  moveRobot(0, 0);
}

void parseData()
{
  _isNewBufferInProgress = false;
 
  // gets the command index
  int idx = readBuffer(3);
  _commandIndex = (uint8_t)idx;

  if (_commandIndex == 1)
  {
    stopRobot();
  }

  if (_commandIndex == 2)
  {
    // retrieves values from hid device
    int leftWheelSpeedSign = readBuffer(4); int leftWheelSpeed = readBuffer(5);
    int rightWheelSpeedSign = readBuffer(6); int rightWheelSpeed = readBuffer(7);

    // sets each motor speed
    int leftMotorSpeed = leftWheelSpeed;
    int rightMotorSpeed = rightWheelSpeed;

    if (leftWheelSpeedSign == 1)
        leftMotorSpeed *= -1;
    if (rightWheelSpeedSign == 1)
        rightMotorSpeed *= -1;

    // sends commands to the robot
    moveRobot(leftMotorSpeed, rightMotorSpeed);
  }

  if (_commandIndex == 3)
  {
    // retrieves values from hid device
    int angleSign = readBuffer(4); int angle = readBuffer(5);

    if (angleSign == 1)
      angle *= -1;
      
    // adjusts the robot angle
    setRobotAngle((double)angle);

  }

  if (_commandIndex == 4)
  {
    // retrieves values from hid device
    int xInitialPositionSign = readBuffer(4); int xInitialPosition = readBuffer(5);
    int yInitialPositionSign = readBuffer(6); int yInitialPosition = readBuffer(7);
    int xTargetPositionSign = readBuffer(8); int xTargetPosition = readBuffer(9);
    int yTargetPositionSign = readBuffer(10); int yTargetPosition = readBuffer(11);
    

    if (xInitialPositionSign == 1)
      xInitialPosition *= -1;
    if (yInitialPositionSign == 1)
      yInitialPosition *= -1;
    if (xTargetPositionSign == 1)
      xTargetPosition *= -1;
    if (yTargetPositionSign == 1)
      yTargetPosition *= -1;
   
    moveRobotToPosition(xInitialPosition, yInitialPosition, xTargetPosition, yTargetPosition);
 
  }
  
  
}

void writeBuffer(int16_t index, unsigned char c)
{
  _serialBuffer[index]=c;
}

unsigned char readBuffer(int16_t index)
{
  return _serialBuffer[index]; 
}

void readSerial()
{
  _isSerialAvailable = false;
  if(Serial.available() > 0)
  {
    _isSerialAvailable = true;
    _serialNewCharRead = Serial.read();
    // uncomment to send back every single received byte
    //Serial.write(_serialNewCharRead);
  }
}

void serialHandle()
{
  readSerial();
  if(_isSerialAvailable)
  {
    // expected string of bytes is [29 ff 55 dataLen commandIndex data zeroPadding]

    // converts to unsigned char
    unsigned char c = _serialNewCharRead & 0xff;

    if((c == 0x55) && (_isNewBufferInProgress == false))
    {
      if(_serialPreviousCharRead == 0xff)
      {
        _serialBufferCurrentIndex=1;
        _isNewBufferInProgress = true;
      }
    }
    else
    {
      _serialPreviousCharRead = c;
      if(_isNewBufferInProgress)
      {
        if(_serialBufferCurrentIndex == 2)
        {
          _serialBufferLen = c; 
          
        }
        else if(_serialBufferCurrentIndex > 2)
        {
          _serialBufferLen--;
        }
        writeBuffer(_serialBufferCurrentIndex, c);
      }
    }
   
    _serialBufferCurrentIndex++;
    
    // ensures the program does not try accessing outside the buffer size 
    if(_serialBufferCurrentIndex > SERIAL_BUFFER_SIZE - 1)
    {
      _serialBufferCurrentIndex=0; 
      _isNewBufferInProgress = false;
    }
    
    // serial buffer is ready to be processed
    if(_isNewBufferInProgress && (_serialBufferLen == 0) && (_serialBufferCurrentIndex > 3))
    { 
      _isNewBufferInProgress = false;
      parseData(); 
      _serialBufferCurrentIndex = 0;
    }

  }
}

void setup()
{
  // intializes the Serial port
  Serial.begin(_baudrate);

  // ensures that the robot is not moving when launched and waits for commands
  stopRobot();

  // initialize the gyro
  _gyro.begin();

  // wait for 2 seconds
  delay(2000);

  // retrieve new values from gyro
  _gyro.update();

  // record the baseline for the theta angle (Rz)
  _thetaBaseline = _gyro.getAngleZ();

  // initializes the index in the input string of bytes
  _serialBufferCurrentIndex = 0x00;
}

void loop()
{
  // handles new input values from HID
  serialHandle();
}

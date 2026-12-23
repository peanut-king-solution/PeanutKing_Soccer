#include <PeanutKingSoccerV4.h>
static PeanutKingSoccerV4 robot;

const char* posName[4] = {"Front", "Right", "Back", "Left"};
bool isWhite[4] = {false, false, false, false}; // White line detection status for each sensor

void setup()
{
  robot.init();
}

void loop()
{
  // Measure the time taken for each sensor check and total time
  uint32_t sensorUs[4] = {0, 0, 0, 0}; // Time taken for each sensor check
  
  uint32_t totalTime = 0; // Total time taken for all sensor checks

  // Check white line detection for each sensor and record the time taken
  for (int i = 0; i < 4; i++)
  {
    uint32_t startTime = micros();  // Start time for sensor checks
    isWhite[i] = robot.isWhiteLine(SensorPos(i)); // Check white line detection for sensor i
    sensorUs[i] = micros() - startTime; // Record time taken for this sensor check
    totalTime += sensorUs[i]; // Accumulate total time
  }

  // Print the results to the Serial Monitor
  for (int i = 0; i < 4; i++)
  {
    // Print the detection status and time taken for each sensor
    Serial.print(posName[i]); Serial.print(": "); Serial.print(isWhite[i] ? "White" : "Not White");
    Serial.print(", Time: "); Serial.print(sensorUs[i]); Serial.println(" us");
  }
  Serial.print("Total time for all sensors: ");
  Serial.print(totalTime);
  Serial.println(" us");
}
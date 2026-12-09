
#ifndef _UC2HUB_H_
#define _UC2HUB_H_


#include "MMDevice.h"
#include "DeviceBase.h"
#include "UC2Tools.h"
#include "UC2SerialResponseParser.h"
#include <string>
#include <vector>
#include <initializer_list>
#include <mutex>


//////////////////////////////////////////////////
///                                            ///
///	Developped by Christian Karras, April 2025 ///
///                                            ///
//////////////////////////////////////////////////

class UC2Hub : public HubBase<UC2Hub>
{
public:
   UC2Hub();
   ~UC2Hub();

   // MMDevice API:
   int  Initialize();
   int  Shutdown();
   void GetName(char* pszName) const;
   bool Busy();

   // Hub API:
   bool SupportsDeviceDetection(void);
   MM::DeviceDetectionStatus DetectDevice(void);
   int  DetectInstalledDevices();

   // Action handlers
   int  OnPort(MM::PropertyBase* pProp, MM::ActionType eAct);

   // Provide access to port name
   std::string GetPort() { return port_; }

   /// <summary>
   /// Send a json command. Does not wait for an answer.
   /// </summary>
   int SendJsonCommand(const std::string& jsonCmd);

   /// <summary>
   /// Send a json command and wait (at most timeoutMs) until a message of one of the expected types arrives.
   /// All messages received in the meantime are processed (positions, done flags, ...).
   /// Returns DEVICE_OK, ERR_UC2_NO_ANSWER on timeout, or a serial error.
   /// </summary>
   int SendJsonCommandAndWait(const std::string& jsonCmd, std::initializer_list<returnState> expected,
                              int timeoutMs, returnState* received = nullptr);

   /// <summary>
   /// Read whatever the board has sent and process all complete messages. Never blocks.
   /// </summary>
   int PollSerial();

   /// <summary>
   /// Mark an axis as moving (call after the move command was sent successfully).
   /// hasTarget = false for homing / moving forever. speed in steps/s.
   /// </summary>
   void StartMotion(int stepperId, bool hasTarget, long target, int speed);
   void StartHoming(int stepperId, int homingTimeoutMs);
   void StopMotion(int stepperId);

   /// <summary>
   /// Send a move / homing command and mark the axis as moving, without letting another thread
   /// process the firmware's answer in between.
   /// </summary>
   int SendMoveCommand(const std::string& jsonCmd, int stepperId, long target, int speed);
   int SendHomingCommand(const std::string& jsonCmd, int stepperId, int homingTimeoutMs);

   /// <summary>
   /// Processes incoming messages and returns true while any of the given axes is still moving.
   /// Falls back to position polling if the firmware does not report the end of a move.
   /// </summary>
   bool UpdateMotion(std::initializer_list<int> stepperIds);

   /// <summary>
   /// Last known position of an axis (processes pending messages first)
   /// </summary>
   long GetPositionSteps(int stepperId);

   /// <summary>
   /// Ask the firmware for all positions (the answer is processed by the next PollSerial / UpdateMotion)
   /// </summary>
   int RequestPositions();

   // getter for tools object (command building, limits)
   UC2Tools& GetUC2Tools() { return uctool_; }

private:
   bool        initialized_;
   std::string port_;
   std::recursive_mutex ioMutex_;
   UC2Tools uctool_;
   UC2SerialResponseParser serParser_;

   int CheckFirmware();
   int ReadAvailable();
   // processes all complete messages; returns true if one of them matched 'expected'
   bool ProcessMessages(std::initializer_list<returnState> expected, returnState* received);
};

#endif // _UC2HUB_H_

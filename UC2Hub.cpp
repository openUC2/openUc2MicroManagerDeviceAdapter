
#include "openUC2.h"
#include "UC2Hub.h"
#include "ModuleInterface.h"
#include "UC2SerialResponseParser.h"
#include "UC2Tools.h"
#include "UC2Defaults.h"
#include <chrono>
#include <cstdlib>
#include <sstream>

namespace {
   double MsSince(std::chrono::steady_clock::time_point t, std::chrono::steady_clock::time_point now)
   {
      return std::chrono::duration<double, std::milli>(now - t).count();
   }
}

UC2Hub::UC2Hub() : initialized_(false), port_("Undefined")
{
   SetErrorText(ERR_NO_PORT_SET, "openUC2 hub: no serial port selected");
   SetErrorText(ERR_UC2_NO_ANSWER, "No answer from the openUC2 board");
   SetErrorText(ERR_INCORRECT_FIRMWARE, "Unsupported openUC2 firmware");

   // Pre-initialization property: the serial port
   CPropertyAction* pAct = new CPropertyAction(this, &UC2Hub::OnPort);
   CreateProperty(MM::g_Keyword_Port, "Undefined", MM::String, false, pAct, true);
}

UC2Hub::~UC2Hub()
{
   Shutdown();
}

void UC2Hub::GetName(char* pszName) const
{
   CDeviceUtils::CopyLimitedString(pszName, g_HubName);
}

bool UC2Hub::Busy()
{
   return false;
}

bool UC2Hub::SupportsDeviceDetection(void)
{
   return true;
}

MM::DeviceDetectionStatus UC2Hub::DetectDevice(void)
{
   if (port_ == "Undefined" || port_.length() == 0)
      return MM::Misconfigured;

   // TODO (WP8): actually query the board here
   return MM::CanCommunicate;
}

int UC2Hub::DetectInstalledDevices()
{
   ClearInstalledDevices();

   const char* names[] = { g_XYStageName, g_ZStageName, g_LaserName1, g_LaserName2, g_LaserName3, g_LaserName4 };
   for (const char* name : names)
   {
      MM::Device* pDev = CreateDevice(name);
      if (pDev) AddInstalledDevice(pDev);
   }
   return DEVICE_OK;
}

int UC2Hub::Initialize()
{
   if (initialized_)
      return DEVICE_OK;

   char portBuffer[MM::MaxStrLength] = { 0 };
   if (GetProperty(MM::g_Keyword_Port, portBuffer) == DEVICE_OK)
      port_ = portBuffer;
   if (port_ == "Undefined" || port_.empty())
      return ERR_NO_PORT_SET;

   int ret = PurgeComPort(port_.c_str());
   if (ret != DEVICE_OK)
   {
      LogMessage("Error purging COM port " + port_);
      return ret;
   }
   serParser_.clear();

   ret = CheckFirmware();
   if (ret != DEVICE_OK)
      return ret;

   CreateProperty("FirmwareName", uctool_.GetFirmwareName().c_str(), MM::String, true);
   CreateProperty("FirmwareVersion", uctool_.GetFirmwareVersion().c_str(), MM::String, true);

   initialized_ = true;
   return DEVICE_OK;
}

int UC2Hub::Shutdown()
{
   initialized_ = false;
   return DEVICE_OK;
}


int UC2Hub::OnPort(MM::PropertyBase* pProp, MM::ActionType eAct)
{
   if (eAct == MM::BeforeGet)
   {
      pProp->Set(port_.c_str());
   }
   else if (eAct == MM::AfterSet)
   {
      if (initialized_)
      {
         // Once initialized, port changes are not allowed
         pProp->Set(port_.c_str());
      }
      else
      {
         pProp->Get(port_);
      }
   }
   return DEVICE_OK;
}


/// <summary>
/// Asks the board for its identification (repeated a few times, since an ESP32 may reboot when the port is opened).
/// Never blocks longer than FirmwareQueryAttempts * FirmwareAttemptTimeoutMs.
/// </summary>
int UC2Hub::CheckFirmware()
{
   std::string cmd;
   uctool_.cmdFirmWareInfo(cmd);

   returnState got = UNKNOWN;
   int ret = ERR_UC2_NO_ANSWER;
   for (int attempt = 0; attempt < UC2Defaults::FirmwareQueryAttempts; ++attempt)
   {
      ret = SendJsonCommandAndWait(cmd, { FIRMWARE_VALID, FIRMWARE_INVALID }, UC2Defaults::FirmwareAttemptTimeoutMs, &got);
      if (ret != ERR_UC2_NO_ANSWER)
         break;
      LogMessage("No answer to /state_get yet, retrying", true);
   }

   if (ret == ERR_UC2_NO_ANSWER)
   {
      std::ostringstream oss;
      oss << "No answer from the openUC2 board on " << port_ << " within "
          << UC2Defaults::FirmwareQueryAttempts * UC2Defaults::FirmwareAttemptTimeoutMs / 1000.0 << " s. "
          << "Check the port, set its BaudRate to 115200, and make sure no other program (ImSwitch, a serial monitor) is using it.";
      SetErrorText(ERR_UC2_NO_ANSWER, oss.str().c_str());
      return ERR_UC2_NO_ANSWER;
   }
   if (ret != DEVICE_OK)
      return ret;

   if (got == FIRMWARE_INVALID)
   {
      std::string msg = "Unsupported openUC2 firmware '" + uctool_.GetFirmwareName() +
                        "' (expected '" + UC2Defaults::StateIdentName + "')";
      SetErrorText(ERR_INCORRECT_FIRMWARE, msg.c_str());
      LogMessage(msg);
      return ERR_INCORRECT_FIRMWARE;
   }

   LogMessage("openUC2 firmware: " + uctool_.GetFirmwareName() + " " + uctool_.GetFirmwareVersion());
   return DEVICE_OK;
}


/// <summary>
/// No response expected
/// </summary>
int UC2Hub::SendJsonCommand(const std::string& jsonCmd)
{
   std::lock_guard<std::recursive_mutex> guard(ioMutex_);

   // don't purge com ports, since it will delete read and write buffer. Could loose data
   LogMessage("UC2 >> " + jsonCmd, true);
   int ret = SendSerialCommand(port_.c_str(), jsonCmd.c_str(), "\n");
   if (ret != DEVICE_OK)
   {
      LogMessage("Error sending to COM port: " + jsonCmd);
      return ret;
   }
   return DEVICE_OK;
}

int UC2Hub::SendJsonCommandAndWait(const std::string& jsonCmd, std::initializer_list<returnState> expected,
                                   int timeoutMs, returnState* received)
{
   std::lock_guard<std::recursive_mutex> guard(ioMutex_);

   int ret = SendJsonCommand(jsonCmd);
   if (ret != DEVICE_OK)
      return ret;

   const auto start = std::chrono::steady_clock::now();
   while (true)
   {
      ret = ReadAvailable();
      if (ret != DEVICE_OK)
         return ret;
      if (ProcessMessages(expected, received))
         return DEVICE_OK;
      if (MsSince(start, std::chrono::steady_clock::now()) >= timeoutMs)
      {
         LogMessage("Timeout waiting for an answer to " + jsonCmd, true);
         return ERR_UC2_NO_ANSWER;
      }
      CDeviceUtils::SleepMs(UC2Defaults::SerialPollSleepMs);
   }
}

/// <summary>
/// Reads everything currently in the port buffer (non blocking)
/// </summary>
int UC2Hub::ReadAvailable()
{
   unsigned char buffer[1024];
   for (int i = 0; i < 64; ++i)
   {
      unsigned long bytesRead = 0;
      int ret = ReadFromComPort(port_.c_str(), buffer, sizeof(buffer), bytesRead);
      if (ret != DEVICE_OK)
         return ret;
      if (bytesRead == 0)
         break;
      serParser_.addInput(std::string(reinterpret_cast<const char*>(buffer), bytesRead));
      if (bytesRead < sizeof(buffer))
         break;
   }
   return DEVICE_OK;
}

bool UC2Hub::ProcessMessages(std::initializer_list<returnState> expected, returnState* received)
{
   bool matched = false;
   while (true)
   {
      std::string msg = serParser_.getFirstReady();
      if (msg.empty())
         break;
      returnState st = uctool_.parseJSon(msg);
      LogMessage("UC2 << " + msg + "  [" + UC2Tools::returnStateToString(st) + "]", true);
      for (returnState e : expected)
      {
         if (st == e)
         {
            matched = true;
            if (received) *received = st;
         }
      }
   }
   return matched;
}

int UC2Hub::PollSerial()
{
   std::lock_guard<std::recursive_mutex> guard(ioMutex_);
   int ret = ReadAvailable();
   ProcessMessages({}, nullptr);
   return ret;
}

int UC2Hub::RequestPositions()
{
   std::string cmd;
   uctool_.cmdGetPos(cmd);
   return SendJsonCommand(cmd);
}

void UC2Hub::StartMotion(int stepperId, bool hasTarget, long target, int speed)
{
   std::lock_guard<std::recursive_mutex> guard(ioMutex_);
   if (!UC2Tools::IsValidStepper(stepperId)) return;
   Stepper& s = uctool_.GetStepperMutable(stepperId);
   const auto now = std::chrono::steady_clock::now();
   const long distance = hasTarget ? std::labs(target - s.position) : 0;
   s.isMoving = true;
   s.hasTarget = hasTarget;
   s.target = target;
   s.expectedMs = (speed > 0) ? 1000.0 * static_cast<double>(distance) / speed : 0.0;
   s.hardTimeoutMs = s.expectedMs + UC2Defaults::MotionHardTimeoutMs;
   s.moveStart = now;
   s.lastPoll = now;
   s.lastPolledPos = s.position;
   s.lastPolledUpdates = s.positionUpdates;
   s.stableCount = 0;
}

void UC2Hub::StartHoming(int stepperId, int homingTimeoutMs)
{
   std::lock_guard<std::recursive_mutex> guard(ioMutex_);
   if (!UC2Tools::IsValidStepper(stepperId)) return;
   StartMotion(stepperId, false, 0, 0);
   Stepper& s = uctool_.GetStepperMutable(stepperId);
   s.expectedMs = UC2Defaults::HomingMinDurationMs;
   s.hardTimeoutMs = static_cast<double>(homingTimeoutMs) + UC2Defaults::MotionHardTimeoutMs;
}

int UC2Hub::SendMoveCommand(const std::string& jsonCmd, int stepperId, long target, int speed)
{
   std::lock_guard<std::recursive_mutex> guard(ioMutex_);
   int ret = SendJsonCommand(jsonCmd);
   if (ret == DEVICE_OK)
      StartMotion(stepperId, true, target, speed);
   return ret;
}

int UC2Hub::SendHomingCommand(const std::string& jsonCmd, int stepperId, int homingTimeoutMs)
{
   std::lock_guard<std::recursive_mutex> guard(ioMutex_);
   int ret = SendJsonCommand(jsonCmd);
   if (ret == DEVICE_OK)
      StartHoming(stepperId, homingTimeoutMs);
   return ret;
}

void UC2Hub::StopMotion(int stepperId)
{
   std::lock_guard<std::recursive_mutex> guard(ioMutex_);
   if (!UC2Tools::IsValidStepper(stepperId)) return;
   Stepper& s = uctool_.GetStepperMutable(stepperId);
   s.isMoving = false;
   s.hasTarget = false;
}

bool UC2Hub::UpdateMotion(std::initializer_list<int> stepperIds)
{
   std::lock_guard<std::recursive_mutex> guard(ioMutex_);
   PollSerial();

   const auto now = std::chrono::steady_clock::now();
   bool anyMoving = false;
   bool needPoll = false;
   for (int id : stepperIds)
   {
      if (!UC2Tools::IsValidStepper(id)) continue;
      Stepper& s = uctool_.GetStepperMutable(id);
      if (!s.isMoving) continue;

      const double elapsed = MsSince(s.moveStart, now);
      if (elapsed > s.hardTimeoutMs)
      {
         std::ostringstream oss;
         oss << "Axis " << id << ": no end-of-move from the firmware after " << elapsed
             << " ms, treating the move as finished (position " << s.position << ")";
         LogMessage(oss.str());
         s.isMoving = false;
         continue;
      }

      // Fallback when the firmware does not report the end of the move: poll the position
      if (elapsed > s.expectedMs + UC2Defaults::MotionGraceMs &&
          MsSince(s.lastPoll, now) >= UC2Defaults::PositionPollIntervalMs)
      {
         if (s.positionUpdates != s.lastPolledUpdates)
         {
            bool done = false;
            if (s.hasTarget && s.position == s.target)
               done = true;
            else if (s.position == s.lastPolledPos)
               done = (++s.stableCount >= UC2Defaults::MotionStableChecks);
            else
               s.stableCount = 0;
            s.lastPolledPos = s.position;
            s.lastPolledUpdates = s.positionUpdates;

            if (done)
            {
               std::ostringstream oss;
               oss << "Axis " << id << ": move finished by position polling (position " << s.position << ")";
               LogMessage(oss.str(), true);
               s.isMoving = false;
               continue;
            }
         }
         s.lastPoll = now;
         needPoll = true;
      }
      anyMoving = true;
   }

   if (needPoll)
      RequestPositions();
   return anyMoving;
}

long UC2Hub::GetPositionSteps(int stepperId)
{
   std::lock_guard<std::recursive_mutex> guard(ioMutex_);
   PollSerial();
   return uctool_.GetPos(stepperId);
}

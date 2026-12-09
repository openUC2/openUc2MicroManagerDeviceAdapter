///////////////////////////////////////////////////////////////////////////////
// UC2FirmwareSim: a Micro-Manager serial port device that emulates the parts of
// the openUC2 ESP32 firmware the openUC2 adapter uses (JSON over serial, framed
// by "++" / "--" lines). Use it instead of a real COM port to test the adapter
// without hardware:
//
//   core.loadDevice("SimPort", "UC2FirmwareSim", "UC2FirmwareSim")
//   core.setProperty("openUC2-Hub", "Port", "SimPort")
//
// Properties for fault injection:
//   Mute          1 = never answer (board not connected / wrong baud rate)
//   DropIsDone    1 = never send the final {"isDone":1} of a move (seen on real firmware)
//   FirmwareName  identifier_name reported by /state_get
// Read-only properties for assertions: LastCommand, CommandCount.
///////////////////////////////////////////////////////////////////////////////

#include "DeviceBase.h"
#include "ModuleInterface.h"

#include <chrono>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <sstream>
#include <string>

namespace {

const char* g_DeviceName = "UC2FirmwareSim";
const int NumSteppers = 4;

using Clock = std::chrono::steady_clock;

bool FindLong(const std::string& text, const std::string& key, long& value, size_t from = 0)
{
   size_t pos = text.find("\"" + key + "\"", from);
   if (pos == std::string::npos) return false;
   pos = text.find(':', pos);
   if (pos == std::string::npos) return false;
   const char* begin = text.c_str() + pos + 1;
   char* end = nullptr;
   long v = std::strtol(begin, &end, 10);
   if (end == begin) return false;
   value = v;
   return true;
}

struct SimAxis
{
   long startPos = 0;
   long targetPos = 0;
   double durationMs = 0;
   Clock::time_point start{};
   bool moving = false;
   bool homing = false;

   long Position(Clock::time_point now) const
   {
      if (!moving) return targetPos;
      const double t = std::chrono::duration<double, std::milli>(now - start).count();
      if (durationMs <= 0 || t >= durationMs) return targetPos;
      return startPos + static_cast<long>((targetPos - startPos) * (t / durationMs));
   }
   bool Finished(Clock::time_point now) const
   {
      return moving && std::chrono::duration<double, std::milli>(now - start).count() >= durationMs;
   }
};

} // namespace


class UC2FirmwareSim : public CSerialBase<UC2FirmwareSim>
{
public:
   UC2FirmwareSim() : initialized_(false), mute_(0), dropIsDone_(0), fwName_("UC2_Feather"), commandCount_(0)
   {
   }

   ~UC2FirmwareSim() { Shutdown(); }

   int Initialize()
   {
      if (initialized_) return DEVICE_OK;
      CreateProperty("Mute", "0", MM::Integer, false, new CPropertyAction(this, &UC2FirmwareSim::OnMute));
      AddAllowedValue("Mute", "0");
      AddAllowedValue("Mute", "1");
      CreateProperty("DropIsDone", "0", MM::Integer, false, new CPropertyAction(this, &UC2FirmwareSim::OnDropIsDone));
      AddAllowedValue("DropIsDone", "0");
      AddAllowedValue("DropIsDone", "1");
      CreateProperty("FirmwareName", fwName_.c_str(), MM::String, false, new CPropertyAction(this, &UC2FirmwareSim::OnFirmwareName));
      CreateProperty("LastCommand", "", MM::String, true, new CPropertyAction(this, &UC2FirmwareSim::OnLastCommand));
      CreateProperty("CommandCount", "0", MM::Integer, true, new CPropertyAction(this, &UC2FirmwareSim::OnCommandCount));
      initialized_ = true;
      return DEVICE_OK;
   }

   int Shutdown() { initialized_ = false; return DEVICE_OK; }
   void GetName(char* name) const { CDeviceUtils::CopyLimitedString(name, g_DeviceName); }
   bool Busy() { return false; }

   // Serial API
   MM::PortType GetPortType() const { return MM::SerialPort; }

   int SetCommand(const char* command, const char* term)
   {
      std::string s(command);
      if (term) s += term;
      return Write(reinterpret_cast<const unsigned char*>(s.c_str()), static_cast<unsigned long>(s.size()));
   }

   int GetAnswer(char* txt, unsigned maxChars, const char* term)
   {
      // Only used by line-based clients; the openUC2 adapter reads raw bytes.
      std::lock_guard<std::mutex> lock(mutex_);
      Advance();
      std::string t = term ? term : "\n";
      std::string buf(out_.begin(), out_.end());
      size_t pos = buf.find(t);
      if (pos == std::string::npos) return DEVICE_SERIAL_TIMEOUT;
      std::string line = buf.substr(0, pos);
      out_.erase(out_.begin(), out_.begin() + pos + t.size());
      CDeviceUtils::CopyLimitedString(txt, line.substr(0, maxChars ? maxChars - 1 : 0).c_str());
      return DEVICE_OK;
   }

   int Write(const unsigned char* buf, unsigned long bufLen)
   {
      std::lock_guard<std::mutex> lock(mutex_);
      in_.append(reinterpret_cast<const char*>(buf), bufLen);
      size_t nl;
      while ((nl = in_.find('\n')) != std::string::npos)
      {
         std::string line = in_.substr(0, nl);
         in_.erase(0, nl + 1);
         if (!line.empty() && line.back() == '\r') line.pop_back();
         if (!line.empty()) Handle(line);
      }
      return DEVICE_OK;
   }

   int Read(unsigned char* buf, unsigned long bufLen, unsigned long& charsRead)
   {
      std::lock_guard<std::mutex> lock(mutex_);
      Advance();
      charsRead = 0;
      while (charsRead < bufLen && !out_.empty())
      {
         buf[charsRead++] = static_cast<unsigned char>(out_.front());
         out_.pop_front();
      }
      return DEVICE_OK;
   }

   int Purge()
   {
      std::lock_guard<std::mutex> lock(mutex_);
      in_.clear();
      out_.clear();
      return DEVICE_OK;
   }

   // Property handlers
   int OnMute(MM::PropertyBase* p, MM::ActionType a) { return IntProp(p, a, mute_); }
   int OnDropIsDone(MM::PropertyBase* p, MM::ActionType a) { return IntProp(p, a, dropIsDone_); }
   int OnFirmwareName(MM::PropertyBase* p, MM::ActionType a)
   {
      if (a == MM::BeforeGet) p->Set(fwName_.c_str());
      else if (a == MM::AfterSet) p->Get(fwName_);
      return DEVICE_OK;
   }
   int OnLastCommand(MM::PropertyBase* p, MM::ActionType a)
   {
      if (a == MM::BeforeGet) { std::lock_guard<std::mutex> lock(mutex_); p->Set(lastCommand_.c_str()); }
      return DEVICE_OK;
   }
   int OnCommandCount(MM::PropertyBase* p, MM::ActionType a)
   {
      if (a == MM::BeforeGet) { std::lock_guard<std::mutex> lock(mutex_); p->Set(commandCount_); }
      return DEVICE_OK;
   }

private:
   bool initialized_;
   long mute_;
   long dropIsDone_;
   std::string fwName_;
   std::string lastCommand_;
   long commandCount_;
   std::string in_;
   std::deque<char> out_;
   SimAxis axes_[NumSteppers];
   std::mutex mutex_;

   static int IntProp(MM::PropertyBase* p, MM::ActionType a, long& v)
   {
      if (a == MM::BeforeGet) p->Set(v);
      else if (a == MM::AfterSet) p->Get(v);
      return DEVICE_OK;
   }

   void Send(const std::string& json)
   {
      if (mute_) return;
      // the firmware uses Serial.println(), i.e. "\r\n" line endings
      const std::string framed = "++\r\n" + json + "\r\n--\r\n";
      out_.insert(out_.end(), framed.begin(), framed.end());
   }

   // Emit end-of-move messages for axes that arrived
   void Advance()
   {
      const auto now = Clock::now();
      for (int id = 0; id < NumSteppers; ++id)
      {
         SimAxis& ax = axes_[id];
         if (!ax.Finished(now)) continue;
         ax.moving = false;
         if (ax.homing)
         {
            ax.homing = false;
            ax.targetPos = 0;
            std::ostringstream h;
            h << "{\"home\":{\"steppers\":{\"axis\":" << id << ",\"pos\":0,\"isDone\":1}},\"qid\":0}";
            Send(h.str());
            std::ostringstream s;
            s << "{\"steppers\":[{\"stepperid\":" << id << ",\"position\":0,\"isDone\":1}],\"qid\":-1}";
            Send(s.str());
         }
         else if (!dropIsDone_)
         {
            std::ostringstream s;
            s << "{\"steppers\":[{\"stepperid\":" << id << ",\"position\":" << ax.targetPos << ",\"isDone\":1}],\"qid\":0}";
            Send(s.str());
         }
      }
   }

   void StartMove(int id, long target, long speed)
   {
      const auto now = Clock::now();
      SimAxis& ax = axes_[id];
      ax.startPos = ax.Position(now);
      ax.targetPos = target;
      ax.durationMs = speed > 0 ? 1000.0 * std::labs(target - ax.startPos) / speed : 0;
      ax.start = now;
      ax.moving = true;
      ax.homing = false;
      std::ostringstream s;
      s << "{\"steppers\":[{\"stepperid\":" << id << ",\"position\":" << ax.startPos << ",\"isDone\":0}],\"qid\":0}";
      Send(s.str());
   }

   void Handle(const std::string& cmd)
   {
      lastCommand_ = cmd;
      ++commandCount_;
      Advance();
      const auto now = Clock::now();

      if (cmd.find("\"/state_get\"") != std::string::npos)
      {
         Send("{\"state\":{\"identifier_name\":\"" + fwName_ + "\",\"identifier_id\":\"V2.0\","
              "\"identifier_version\":\"sim-1.0\",\"identifier_author\":\"sim\",\"pindef\":\"UC2_3\"},\"qid\":0}");
      }
      else if (cmd.find("\"/motor_get\"") != std::string::npos)
      {
         std::ostringstream s;
         s << "{\"motor\":{\"steppers\":[";
         for (int id = 0; id < NumSteppers; ++id)
         {
            if (id) s << ",";
            s << "{\"stepperid\":" << id << ",\"position\":" << axes_[id].Position(now) << "}";
         }
         s << "]},\"qid\":0}";
         Send(s.str());
      }
      else if (cmd.find("\"/motor_act\"") != std::string::npos)
      {
         long id = -1;
         if (!FindLong(cmd, "stepperid", id) || id < 0 || id >= NumSteppers) return;
         long v = 0;
         if (FindLong(cmd, "isstop", v) && v == 1)
         {
            SimAxis& ax = axes_[id];
            ax.targetPos = ax.Position(now);
            ax.moving = false;
            ax.homing = false;
            std::ostringstream s;
            s << "{\"steppers\":[{\"stepperid\":" << id << ",\"position\":" << ax.targetPos << ",\"isDone\":1}],\"qid\":0}";
            Send(s.str());
            return;
         }
         long pos = 0, speed = 1000, isabs = 0;
         FindLong(cmd, "position", pos);
         FindLong(cmd, "speed", speed);
         FindLong(cmd, "isabs", isabs);
         const long current = axes_[id].Position(now);
         StartMove(id, isabs ? pos : current + pos, std::labs(speed));
      }
      else if (cmd.find("\"/home_act\"") != std::string::npos)
      {
         long id = -1;
         if (!FindLong(cmd, "stepperid", id) || id < 0 || id >= NumSteppers) return;
         SimAxis& ax = axes_[id];
         ax.startPos = ax.Position(now);
         ax.targetPos = ax.startPos;   // stays put while "searching" the endstop, then jumps to 0
         ax.durationMs = 800;
         ax.start = now;
         ax.moving = true;
         ax.homing = true;
      }
      else if (cmd.find("\"/laser_act\"") != std::string::npos)
      {
         long id = 0, val = 0;
         FindLong(cmd, "LASERid", id);
         FindLong(cmd, "LASERval", val);
         std::ostringstream s;
         s << "{\"laser\":{\"LASERid\":" << id << ",\"LASERval\":" << val << ",\"isDone\":1},\"qid\":0}";
         Send(s.str());
      }
   }
};


MODULE_API void InitializeModuleData()
{
   RegisterDevice(g_DeviceName, MM::SerialDevice, "Simulated openUC2 firmware (for tests)");
}

MODULE_API MM::Device* CreateDevice(const char* deviceName)
{
   if (deviceName && std::string(deviceName) == g_DeviceName)
      return new UC2FirmwareSim();
   return nullptr;
}

MODULE_API void DeleteDevice(MM::Device* pDevice)
{
   delete pDevice;
}

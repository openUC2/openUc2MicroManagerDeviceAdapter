///////////////////////////////////////////////////////////////////////////////
// UC2FirmwareSim: a Micro-Manager serial port device that emulates the parts of
// the openUC2 ESP32 firmware the openUC2 adapter uses (JSON over serial, framed
// by "++" / "--" lines). Use it instead of a real COM port to test the adapter
// without hardware:
//
//   core.loadDevice("SimPort", "UC2FirmwareSim", "UC2FirmwareSim")
//   core.setProperty("openUC2-Hub", "Port", "SimPort")
//
// Messages follow firmware v2026.0.0-beta.4 (UC2_Feather, measured on a real board): every answer echoes the
// command's qid, moves are acknowledged with isDone:0, each axis reports isDone:1 at its end and the command
// ends with {"qid":N,"state":"done"}.
//
// Properties for fault injection:
//   Mute          1 = never answer (board not connected / wrong baud rate)
//   DropIsDone    1 = never send the end of a move (isDone:1 / state:done)
//   LegacyFirmware 1 = do not echo qids (qid 0) and send no state:done (older firmware)
//   FirmwareName  identifier_name reported by /state_get
//   Emergency     1 = send an e-stop message and stop all axes, 0 = release it
//   ExternalMoveX set the X position counter without a command (joystick)
//   HardLimitX    1 = report X's hard limit as triggered in the full /motor_get status
//   RejectTask    answer this task (e.g. "/ledarr_act") like firmware without it: {"qid":-1,"success":-1}
// Read-only properties for assertions: LastCommand, CommandCount, LaserValues, ScanCount.
// Stage scans ("stagescan" with "coordinates") are executed: per point move, tPre, {"cam":1,"frame":n},
// tTrig + tPost, then {"stagescan":true,"frames":N,...,"success":1}.
///////////////////////////////////////////////////////////////////////////////

#include "DeviceBase.h"
#include "ModuleInterface.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <deque>
#include <map>
#include <set>
#include <vector>
#include <mutex>
#include <sstream>
#include <string>

namespace {

const char* g_DeviceName = "UC2FirmwareSim";
const int NumSteppers = 4;
const int NumLasers = 4;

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
   long qid = 0;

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
   UC2FirmwareSim() : initialized_(false), mute_(0), dropIsDone_(0), legacy_(0), emergency_(0), fwName_("UC2_Feather"), commandCount_(0)
   {
      for (int i = 0; i < NumLasers; ++i) laserVal_[i] = 0;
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
      CreateProperty("LegacyFirmware", "0", MM::Integer, false, new CPropertyAction(this, &UC2FirmwareSim::OnLegacy));
      AddAllowedValue("LegacyFirmware", "0");
      AddAllowedValue("LegacyFirmware", "1");
      CreateProperty("Emergency", "0", MM::Integer, false, new CPropertyAction(this, &UC2FirmwareSim::OnEmergency));
      AddAllowedValue("Emergency", "0");
      AddAllowedValue("Emergency", "1");
      CreateProperty("ExternalMoveX", "0", MM::Integer, false, new CPropertyAction(this, &UC2FirmwareSim::OnExternalMoveX));
      CreateProperty("LaserValues", "", MM::String, true, new CPropertyAction(this, &UC2FirmwareSim::OnLaserValues));
      CreateProperty("HardLimitX", "0", MM::Integer, false, new CPropertyAction(this, &UC2FirmwareSim::OnHardLimitX));
      CreateProperty("RejectTask", "", MM::String, false, new CPropertyAction(this, &UC2FirmwareSim::OnRejectTask));
      CreateProperty("ScanCount", "0", MM::Integer, true, new CPropertyAction(this, &UC2FirmwareSim::OnScanCount));
      CreateProperty("LastScan", "", MM::String, true, new CPropertyAction(this, &UC2FirmwareSim::OnLastScan));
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
   int OnLegacy(MM::PropertyBase* p, MM::ActionType a) { return IntProp(p, a, legacy_); }
   int OnEmergency(MM::PropertyBase* p, MM::ActionType a)
   {
      if (a == MM::BeforeGet) { p->Set(emergency_); return DEVICE_OK; }
      if (a != MM::AfterSet) return DEVICE_OK;
      std::lock_guard<std::mutex> lock(mutex_);
      p->Get(emergency_);
      if (emergency_)
      {
         const auto now = Clock::now();
         for (SimAxis& ax : axes_) { ax.targetPos = ax.Position(now); ax.moving = false; ax.homing = false; }
         pending_.clear();
         Send("{\"emergency\":{\"active\":1,\"reason\":\"estop\",\"msg\":\"sim e-stop\"},\"qid\":0}");
      }
      else
         Send("{\"emergency\":{\"active\":0,\"reason\":\"estop\",\"msg\":\"released\"},\"qid\":0}");
      return DEVICE_OK;
   }
   int OnExternalMoveX(MM::PropertyBase* p, MM::ActionType a)
   {
      if (a == MM::BeforeGet) { std::lock_guard<std::mutex> lock(mutex_); p->Set(axes_[1].Position(Clock::now())); }
      else if (a == MM::AfterSet)
      {
         std::lock_guard<std::mutex> lock(mutex_);
         long v = 0;
         p->Get(v);
         axes_[1].targetPos = v;
         axes_[1].moving = false;
      }
      return DEVICE_OK;
   }
   int OnHardLimitX(MM::PropertyBase* p, MM::ActionType a) { return IntProp(p, a, hardLimitX_); }
   int OnScanCount(MM::PropertyBase* p, MM::ActionType a) { return IntProp(p, a, scanCount_); }
   int OnLastScan(MM::PropertyBase* p, MM::ActionType a)
   {
      if (a == MM::BeforeGet) { std::lock_guard<std::mutex> lock(mutex_); p->Set(lastScan_.c_str()); }
      return DEVICE_OK;
   }
   int OnRejectTask(MM::PropertyBase* p, MM::ActionType a)
   {
      if (a == MM::BeforeGet) p->Set(rejectTask_.c_str());
      else if (a == MM::AfterSet) p->Get(rejectTask_);
      return DEVICE_OK;
   }
   int OnLaserValues(MM::PropertyBase* p, MM::ActionType a)
   {
      if (a == MM::BeforeGet)
      {
         std::lock_guard<std::mutex> lock(mutex_);
         std::ostringstream s;
         for (int i = 0; i < NumLasers; ++i) s << (i ? "," : "") << laserVal_[i];
         p->Set(s.str().c_str());
      }
      return DEVICE_OK;
   }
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
   long legacy_;
   long emergency_;
   long laserVal_[NumLasers];
   std::map<long, std::set<int>> pending_;   // qid -> axes still moving
   long hardLimitX_ = 0;
   long scanCount_ = 0;
   std::string lastScan_;
   std::string rejectTask_;

   struct ScanEvent { double tMs; long x, y, z; bool hasZ; };
   std::vector<ScanEvent> scan_;
   size_t scanNext_ = 0;
   double scanEndMs_ = 0;
   Clock::time_point scanStart_{};
   bool scanRunning_ = false;
   long scanQid_ = 0;

   void FinishScan(bool aborted)
   {
      std::ostringstream s;
      s << "{\"stagescan\":true,\"frames\":" << scanNext_ << ",\"moveTimeouts\":0,\"aborted\":" << (aborted ? 1 : 0)
        << ",\"qid\":" << scanQid_ << ",\"success\":" << (aborted ? 0 : 1) << "}";
      Send(s.str());
      scanRunning_ = false;
   }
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

   long Q(long qid) const { return legacy_ ? 0 : qid; }

   void SendDone(long qid)
   {
      if (legacy_) return;
      std::ostringstream s;
      s << "{\"qid\":" << qid << ",\"state\":\"done\"}";
      Send(s.str());
   }

   // Emit end-of-move messages for axes that arrived
   void Advance()
   {
      const auto now = Clock::now();
      if (scanRunning_)
      {
         const double t = std::chrono::duration<double, std::milli>(now - scanStart_).count();
         while (scanNext_ < scan_.size() && t >= scan_[scanNext_].tMs)
         {
            const ScanEvent& e = scan_[scanNext_];
            axes_[1].targetPos = e.x; axes_[1].moving = false;
            axes_[2].targetPos = e.y; axes_[2].moving = false;
            if (e.hasZ) { axes_[3].targetPos = e.z; axes_[3].moving = false; }
            std::ostringstream c;
            c << "{\"cam\":1,\"frame\":" << scanNext_ << "}";
            Send(c.str());
            ++scanNext_;
         }
         if (scanNext_ >= scan_.size() && t >= scanEndMs_)
            FinishScan(false);
      }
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
            s << "{\"steppers\":[{\"stepperid\":" << id << ",\"position\":" << ax.targetPos << ",\"isDone\":1}],\"qid\":" << Q(ax.qid) << "}";
            Send(s.str());
            auto it = pending_.find(ax.qid);
            if (it != pending_.end())
            {
               it->second.erase(id);
               if (it->second.empty())
               {
                  SendDone(ax.qid);
                  pending_.erase(it);
               }
            }
         }
      }
   }

   void Handle(const std::string& cmd)
   {
      lastCommand_ = cmd;
      ++commandCount_;
      Advance();
      const auto now = Clock::now();
      long qid = 0;
      FindLong(cmd, "qid", qid);

      if (!rejectTask_.empty() && cmd.find("\"" + rejectTask_ + "\"") != std::string::npos)
      {
         Send("{\"qid\":-1,\"success\":-1}");
         return;
      }

      if (cmd.find("\"/state_get\"") != std::string::npos)
      {
         std::ostringstream s;
         s << "{\"state\":{\"identifier_name\":\"" << fwName_ << "\",\"identifier_id\":\"V2.0\","
              "\"identifier_version\":\"sim-1.0\",\"identifier_author\":\"sim\",\"pindef\":\"UC2_3\"},\"qid\":" << Q(qid) << "}";
         Send(s.str());
      }
      else if (cmd.find("\"/modules_get\"") != std::string::npos)
      {
         if (legacy_) return;   // older firmware: unknown task
         std::ostringstream s;
         s << "{\"modules\":{\"led\":1,\"motor\":1,\"message\":1,\"home\":1,\"analogin\":0,\"laser\":1},\"qid\":" << qid << "}";
         Send(s.str());
      }
      else if (cmd.find("\"/motor_get\"") != std::string::npos)
      {
         const bool full = cmd.find("\"position\"") == std::string::npos;   // without "position":1 -> full status
         std::ostringstream s;
         s << "{\"motor\":{\"steppers\":[";
         for (int id = 0; id < NumSteppers; ++id)
         {
            if (id) s << ",";
            s << "{\"stepperid\":" << id << ",\"position\":" << axes_[id].Position(now);
            if (full)
               s << ",\"isRunning\":" << (axes_[id].moving ? 1 : 0) << ",\"hardLimitEnabled\":1,\"hardLimitPolarity\":1,\"hardLimitTriggered\":"
                 << ((id == 1 && hardLimitX_) ? 1 : 0);
            s << "}";
         }
         s << "]},\"qid\":" << Q(qid) << "}";
         Send(s.str());
      }
      else if (cmd.find("\"/motor_act\"") != std::string::npos && cmd.find("\"stagescan\"") != std::string::npos)
      {
         long v = 0;
         if (FindLong(cmd, "stopped", v) && v == 1 && cmd.find("\"coordinates\"") == std::string::npos)
         {
            if (scanRunning_) FinishScan(true);
            return;
         }
         if (scanRunning_ || emergency_) return;
         long tPre = 0, tPost = 0, tTrig = 1, speed = 20000;
         FindLong(cmd, "tPre", tPre);
         FindLong(cmd, "tPost", tPost);
         FindLong(cmd, "tTrig", tTrig);
         FindLong(cmd, "speed", speed);
         if (speed <= 0) speed = 20000;
         scan_.clear();
         double t = 0;
         long px = axes_[1].Position(now), py = axes_[2].Position(now), pz = axes_[3].Position(now);
         size_t from = cmd.find("\"coordinates\"");
         size_t end = cmd.find(']', from);
         while (from != std::string::npos)
         {
            size_t b = cmd.find('{', from);
            if (b == std::string::npos || b > end) break;
            size_t e = cmd.find('}', b);
            const std::string el = cmd.substr(b, e - b + 1);
            ScanEvent ev{};
            FindLong(el, "x", ev.x);
            FindLong(el, "y", ev.y);
            ev.hasZ = FindLong(el, "z", ev.z);
            long d = std::max(std::labs(ev.x - px), std::labs(ev.y - py));
            if (ev.hasZ) d = std::max(d, std::labs(ev.z - pz));
            t += 1000.0 * d / speed + tPre;
            ev.tMs = t;
            t += std::max(tTrig, 1L) + tPost;
            px = ev.x; py = ev.y; if (ev.hasZ) pz = ev.z;
            scan_.push_back(ev);
            from = e + 1;
         }
         ++scanCount_;
         lastScan_ = cmd;
         scanNext_ = 0;
         scanEndMs_ = t;
         scanStart_ = now;
         scanQid_ = qid;
         scanRunning_ = true;
         SendDone(qid);
      }
      else if (cmd.find("\"/motor_act\"") != std::string::npos && cmd.find("\"setpos\"") != std::string::npos)
      {
         size_t from = 0;
         long id = -1;
         while ((from = cmd.find("\"stepperid\"", from)) != std::string::npos)
         {
            long val = 0;
            if (FindLong(cmd, "stepperid", id, from) && FindLong(cmd, "posval", val, from) && id >= 0 && id < NumSteppers)
            {
               axes_[id].targetPos = val;
               axes_[id].moving = false;
            }
            from += 10;
         }
         std::ostringstream s;
         s << "{\"qid\":" << Q(qid) << ",\"return\":1}";
         Send(s.str());
      }
      else if (cmd.find("\"/motor_act\"") != std::string::npos)
      {
         // one or more axes; each element of the steppers list is {...} without nested objects
         std::vector<std::string> elements;
         size_t pos = cmd.find('[');
         while (pos != std::string::npos)
         {
            size_t b = cmd.find('{', pos);
            if (b == std::string::npos) break;
            size_t e = cmd.find('}', b);
            if (e == std::string::npos) break;
            elements.push_back(cmd.substr(b, e - b + 1));
            pos = e + 1;
            if (cmd.find(']', pos) < cmd.find('{', pos)) break;
         }

         std::ostringstream ack;
         ack << "{\"steppers\":[";
         bool first = true;
         for (const std::string& el : elements)
         {
            long id = -1;
            if (!FindLong(el, "stepperid", id) || id < 0 || id >= NumSteppers) continue;
            ack << (first ? "" : ",") << "{\"stepperid\":" << id << ",\"isDone\":0}";
            first = false;
         }
         ack << "],\"qid\":" << Q(qid) << "}";
         Send(ack.str());

         for (const std::string& el : elements)
         {
            long id = -1;
            if (!FindLong(el, "stepperid", id) || id < 0 || id >= NumSteppers) continue;
            SimAxis& ax = axes_[id];
            long v = 0;
            long target = 0;
            long speed = 1000;
            if (FindLong(el, "isstop", v) && v == 1)
            {
               target = ax.Position(now);
               speed = 0;
            }
            else
            {
               long p = 0, isabs = 0;
               FindLong(el, "position", p);
               FindLong(el, "speed", speed);
               FindLong(el, "isabs", isabs);
               target = isabs ? p : ax.Position(now) + p;
            }
            if (emergency_) target = ax.Position(now);
            ax.startPos = ax.Position(now);
            ax.targetPos = target;
            ax.durationMs = speed > 0 ? 1000.0 * std::labs(target - ax.startPos) / std::labs(speed) : 0;
            ax.start = now;
            ax.moving = true;
            ax.homing = false;
            ax.qid = qid;
            pending_[qid].insert(static_cast<int>(id));
         }
      }
      else if (cmd.find("\"/home_act\"") != std::string::npos)
      {
         long id = -1;
         if (!FindLong(cmd, "stepperid", id) || id < 0 || id >= NumSteppers) return;
         // the command itself is "done" at once; the end of homing comes later as a "home" message
         SendDone(qid);
         if (emergency_) return;
         SimAxis& ax = axes_[id];
         ax.startPos = ax.Position(now);
         ax.targetPos = ax.startPos;   // stays put while "searching" the endstop, then jumps to 0
         ax.durationMs = 800;
         ax.start = now;
         ax.moving = true;
         ax.homing = true;
         ax.qid = -1;
      }
      else if (cmd.find("\"/laser_get\"") != std::string::npos)
      {
         const int pins[NumLasers] = { -1, 12, 4, 2 };
         std::ostringstream s;
         s << "{\"laser\":{\"LASER1pin\":12,\"LASER2pin\":4,\"LASER3pin\":2,\"lasers\":[";
         for (int i = 0; i < NumLasers; ++i)
            s << (i ? "," : "") << "{\"LASERid\":" << i << ",\"LASERpin\":" << pins[i] << ",\"LASERval\":" << laserVal_[i]
              << ",\"LASERmax\":1024,\"LASERRes\":10}";
         s << "]},\"qid\":" << Q(qid) << "}";
         Send(s.str());
      }
      else if (cmd.find("\"/laser_act\"") != std::string::npos)
      {
         long id = 0, val = 0;
         FindLong(cmd, "LASERid", id);
         FindLong(cmd, "LASERval", val);
         if (id >= 0 && id < NumLasers) laserVal_[id] = val;
         SendDone(qid);
         Send("{\"return\":1}");
         std::ostringstream s;
         s << "{\"laser\":{\"LASERid\":" << id << ",\"LASERval\":" << val << ",\"isDone\":1},\"qid\":" << Q(qid) << "}";
         Send(s.str());
      }
      else if (cmd.find("\"/ledarr_act\"") != std::string::npos)
      {
         SendDone(qid);
         Send("{\"return\":0}");
      }
      else
      {
         // what the firmware sends for a task it does not know
         Send("{\"qid\":-1,\"success\":-1}");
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

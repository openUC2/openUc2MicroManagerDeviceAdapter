#include "ZStage.h"
#include "UC2Hub.h"
#include <sstream>
#include <cmath>
#include "UC2Defaults.h"
#include "UC2PropertyHelpers.h"

ZStage::ZStage() :
   initialized_(false),
   hub_(nullptr),
   speedZ_(UC2Defaults::ZAxSpeed),
   homeDirZ_(UC2Defaults::ZAxHomingDirection >= 0 ? 1 : -1),
   homeSpeedZ_(UC2Defaults::ZAxHomingSpeed),
   homePolarityZ_(UC2Defaults::ZAxHomingEndStopPolarity > 0 ? 1 : -1),
   homeTimeOutZ_(UC2Defaults::ZAxHomingTimeOut)
{
   SetErrorText(ERR_UC2_NO_HUB, "openUC2 hub not found: load openUC2-Hub and make it the parent of this device");
}

ZStage::~ZStage()
{
   Shutdown();
}

int ZStage::Initialize()
{
   if (initialized_)
      return DEVICE_OK;

   hub_ = dynamic_cast<UC2Hub*>(GetParentHub());
   if (!hub_)
      return ERR_UC2_NO_HUB;

   CreateProperty("SpeedZ", std::to_string(speedZ_).c_str(), MM::Integer, false, new CPropertyAction(this, &ZStage::OnSpeedZ));
   SetPropertyLimits("SpeedZ", UC2Defaults::ZAxMinSpeed, UC2Defaults::ZAxMaxSpeed);

   CreateProperty("HomeSpeedZ", std::to_string(homeSpeedZ_).c_str(), MM::Integer, false, new CPropertyAction(this, &ZStage::OnHomeSpeedZ));
   SetPropertyLimits("HomeSpeedZ", UC2Defaults::ZAxMinSpeed, UC2Defaults::ZAxMaxSpeed);

   CreateProperty("HomeTimeoutZ", std::to_string(homeTimeOutZ_).c_str(), MM::Integer, false, new CPropertyAction(this, &ZStage::OnHomeTimeoutZ));
   SetPropertyLimits("HomeTimeoutZ", UC2Defaults::MinHomingTimeOut, UC2Defaults::MaxHomingTimeOut);

   CreateProperty("HomePolarityZ", homePolarityZ_ > 0 ? "POS" : "NEG", MM::String, false, new CPropertyAction(this, &ZStage::OnHomePolarityZ));
   AddAllowedValue("HomePolarityZ", "POS");
   AddAllowedValue("HomePolarityZ", "NEG");

   CreateProperty("HomeDirectionZ", homeDirZ_ >= 0 ? "POS" : "NEG", MM::String, false, new CPropertyAction(this, &ZStage::OnHomeDirectionZ));
   AddAllowedValue("HomeDirectionZ", "POS");
   AddAllowedValue("HomeDirectionZ", "NEG");

   std::string cmd;
   hub_->GetUC2Tools().cmdGetPos(cmd);
   returnState got = UNKNOWN;
   int ret = hub_->SendJsonCommandAndWait(cmd, { MOTOR }, UC2Defaults::CommandAnswerTimeoutMs, &got);
   if (ret != DEVICE_OK)
   {
      std::string msg = "openUC2 Z stage: no answer to the position request (" + UC2Tools::returnStateToString(got) + ")";
      SetErrorText(ERR_UC2JSON_ERR, msg.c_str());
      return ret == ERR_UC2_NO_ANSWER ? ERR_UC2JSON_ERR : ret;
   }

   std::ostringstream oss;
   oss << "UC2 Z Stage: initial position z = " << hub_->GetPositionSteps(UC2Defaults::ZAxID) << " steps";
   LogMessage(oss.str(), true);
   initialized_ = true;
   return DEVICE_OK;
}

int ZStage::Shutdown()
{
   initialized_ = false;
   return DEVICE_OK;
}

void ZStage::GetName(char* name) const
{
   CDeviceUtils::CopyLimitedString(name, g_ZStageName);
}

bool ZStage::Busy()
{
   if (!initialized_) return false;
   return hub_->UpdateMotion({ UC2Defaults::ZAxID });
}

int ZStage::SetPositionSteps(long steps)
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   std::ostringstream msg;
   msg << "Moving to steps z = " << steps;
   LogMessage(msg.str(), true);

   if (hub_->GetPositionSteps(UC2Defaults::ZAxID) == steps)
      return DEVICE_OK;

   std::string cmd;
   int ret = hub_->GetUC2Tools().cmdMoveMotorAbs(UC2Defaults::ZAxID, steps, speedZ_, cmd);
   if (ret != DEVICE_OK)
   {
      SetErrorText(ret, cmd.c_str());
      return ret;
   }
   ret = hub_->SendMoveCommand(cmd, UC2Defaults::ZAxID, steps, speedZ_);
   if (ret != DEVICE_OK) return ret;
   return DEVICE_OK;
}

int ZStage::GetPositionSteps(long& steps)
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   steps = hub_->GetPositionSteps(UC2Defaults::ZAxID);
   return DEVICE_OK;
}

// Additional helper; not declared in base so no 'override'
int ZStage::SetRelativePositionSteps(long steps)
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   if (steps == 0) return DEVICE_OK;
   std::ostringstream msg;
   msg << "Moving relative by steps z = " << steps;
   LogMessage(msg.str(), true);

   const long start = hub_->GetPositionSteps(UC2Defaults::ZAxID);
   std::string cmd;
   int ret = hub_->GetUC2Tools().cmdMoveMotorRel(UC2Defaults::ZAxID, steps, speedZ_, cmd);
   if (ret != DEVICE_OK)
   {
      SetErrorText(ret, cmd.c_str());
      return ret;
   }
   ret = hub_->SendMoveCommand(cmd, UC2Defaults::ZAxID, start + steps, speedZ_);
   if (ret != DEVICE_OK) return ret;
   return DEVICE_OK;
}

int ZStage::Home()
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   std::string cmd;
   int ret = hub_->GetUC2Tools().cmdHome(UC2Defaults::ZAxID, homeTimeOutZ_, homeSpeedZ_, homeDirZ_, homePolarityZ_, cmd);
   if (ret != DEVICE_OK)
   {
      SetErrorText(ret, cmd.c_str());
      return ret;
   }
   ret = hub_->SendHomingCommand(cmd, UC2Defaults::ZAxID, homeTimeOutZ_);
   if (ret != DEVICE_OK) return ret;
   return DEVICE_OK;
}

int ZStage::Stop()
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   std::string cmd;
   hub_->GetUC2Tools().cmdStopMotor(UC2Defaults::ZAxID, cmd);
   int ret = hub_->SendJsonCommand(cmd);
   hub_->StopMotion(UC2Defaults::ZAxID);
   hub_->RequestPositions();
   return ret;
}

int ZStage::GetLimits(double& min, double& max)
{
   min = UC2Defaults::ZAxMinPos * UC2Defaults::ZStepSizeUM;
   max = UC2Defaults::ZAxMaxPos * UC2Defaults::ZStepSizeUM;
   return DEVICE_OK;
}

int ZStage::SetPositionUm(double z)
{
   long steps = std::lround(z / UC2Defaults::ZStepSizeUM);
   return SetPositionSteps(steps);
}

int ZStage::GetPositionUm(double& z)
{
   long steps = 0;
   int ret = GetPositionSteps(steps);
   if (ret != DEVICE_OK)
      return ret;
   z = steps * UC2Defaults::ZStepSizeUM;
   return DEVICE_OK;
}

int ZStage::SetOrigin()
{
   // TODO (WP4): set the firmware position to 0 via /motor_act "setpos"
   return DEVICE_OK;
}

int ZStage::IsStageSequenceable(bool& isSequenceable) const
{
   isSequenceable = false;
   return DEVICE_OK;
}

bool ZStage::IsContinuousFocusDrive() const
{
   return false;
}


int ZStage::OnSpeedZ(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleInt(pProp, eAct, speedZ_); }
int ZStage::OnHomeSpeedZ(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleInt(pProp, eAct, homeSpeedZ_); }
int ZStage::OnHomeTimeoutZ(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleInt(pProp, eAct, homeTimeOutZ_); }
int ZStage::OnHomePolarityZ(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleSign(pProp, eAct, homePolarityZ_); }
int ZStage::OnHomeDirectionZ(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleSign(pProp, eAct, homeDirZ_); }

#include "XYStage.h"
#include "UC2Hub.h"
#include <sstream>
#include "UC2Defaults.h"
#include "UC2PropertyHelpers.h"



XYStage::XYStage() :
   initialized_(false),
   hub_(nullptr),
   speedX_(UC2Defaults::XAxSpeed),
   speedY_(UC2Defaults::YAxSpeed),
   homeDirX_(UC2Defaults::XAxHomingDirection >= 0 ? 1 : -1),
   homeDirY_(UC2Defaults::YAxHomingDirection >= 0 ? 1 : -1),
   homeSpeedX_(UC2Defaults::XAxHomingSpeed),
   homeSpeedY_(UC2Defaults::YAxHomingSpeed),
   homePolarityX_(UC2Defaults::XAxHomingEndStopPolarity > 0 ? 1 : -1),
   homePolarityY_(UC2Defaults::YAxHomingEndStopPolarity > 0 ? 1 : -1),
   homeTimeOutX_(UC2Defaults::XAxHomingTimeOut),
   homeTimeOutY_(UC2Defaults::YAxHomingTimeOut)
{
   SetErrorText(ERR_UC2_NO_HUB, "openUC2 hub not found: load openUC2-Hub and make it the parent of this device");
}

XYStage::~XYStage()
{
   Shutdown();
}

int XYStage::Initialize()
{
   if (initialized_)
      return DEVICE_OK;

   hub_ = dynamic_cast<UC2Hub*>(GetParentHub());
   if (!hub_)
      return ERR_UC2_NO_HUB;

   CreateProperty("SpeedX", std::to_string(speedX_).c_str(), MM::Integer, false, new CPropertyAction(this, &XYStage::OnSpeedX));
   SetPropertyLimits("SpeedX", UC2Defaults::XAxMinSpeed, UC2Defaults::XAxMaxSpeed);

   CreateProperty("SpeedY", std::to_string(speedY_).c_str(), MM::Integer, false, new CPropertyAction(this, &XYStage::OnSpeedY));
   SetPropertyLimits("SpeedY", UC2Defaults::YAxMinSpeed, UC2Defaults::YAxMaxSpeed);

   CreateProperty("HomeSpeedX", std::to_string(homeSpeedX_).c_str(), MM::Integer, false, new CPropertyAction(this, &XYStage::OnHomeSpeedX));
   SetPropertyLimits("HomeSpeedX", UC2Defaults::XAxMinSpeed, UC2Defaults::XAxMaxSpeed);

   CreateProperty("HomeSpeedY", std::to_string(homeSpeedY_).c_str(), MM::Integer, false, new CPropertyAction(this, &XYStage::OnHomeSpeedY));
   SetPropertyLimits("HomeSpeedY", UC2Defaults::YAxMinSpeed, UC2Defaults::YAxMaxSpeed);

   CreateProperty("HomeTimeoutX", std::to_string(homeTimeOutX_).c_str(), MM::Integer, false, new CPropertyAction(this, &XYStage::OnHomeTimeoutX));
   SetPropertyLimits("HomeTimeoutX", UC2Defaults::MinHomingTimeOut, UC2Defaults::MaxHomingTimeOut);

   CreateProperty("HomeTimeoutY", std::to_string(homeTimeOutY_).c_str(), MM::Integer, false, new CPropertyAction(this, &XYStage::OnHomeTimeoutY));
   SetPropertyLimits("HomeTimeoutY", UC2Defaults::MinHomingTimeOut, UC2Defaults::MaxHomingTimeOut);

   CreateProperty("HomePolarityX", homePolarityX_ > 0 ? "POS" : "NEG", MM::String, false, new CPropertyAction(this, &XYStage::OnHomePolarityX));
   AddAllowedValue("HomePolarityX", "POS");
   AddAllowedValue("HomePolarityX", "NEG");

   CreateProperty("HomePolarityY", homePolarityY_ > 0 ? "POS" : "NEG", MM::String, false, new CPropertyAction(this, &XYStage::OnHomePolarityY));
   AddAllowedValue("HomePolarityY", "POS");
   AddAllowedValue("HomePolarityY", "NEG");

   CreateProperty("HomeDirectionX", homeDirX_ >= 0 ? "POS" : "NEG", MM::String, false, new CPropertyAction(this, &XYStage::OnHomeDirectionX));
   AddAllowedValue("HomeDirectionX", "POS");
   AddAllowedValue("HomeDirectionX", "NEG");

   CreateProperty("HomeDirectionY", homeDirY_ >= 0 ? "POS" : "NEG", MM::String, false, new CPropertyAction(this, &XYStage::OnHomeDirectionY));
   AddAllowedValue("HomeDirectionY", "POS");
   AddAllowedValue("HomeDirectionY", "NEG");

   std::string cmd;
   hub_->GetUC2Tools().cmdGetPos(cmd);
   returnState got = UNKNOWN;
   int ret = hub_->SendJsonCommandAndWait(cmd, { MOTOR }, UC2Defaults::CommandAnswerTimeoutMs, &got);
   if (ret != DEVICE_OK)
   {
      std::string msg = "openUC2 XY stage: no answer to the position request (" + UC2Tools::returnStateToString(got) + ")";
      SetErrorText(ERR_UC2JSON_ERR, msg.c_str());
      return ret == ERR_UC2_NO_ANSWER ? ERR_UC2JSON_ERR : ret;
   }

   std::ostringstream oss;
   oss << "UC2 XY Stage: initial position x = " << hub_->GetPositionSteps(UC2Defaults::XAxID)
       << ", y = " << hub_->GetPositionSteps(UC2Defaults::YAxID) << " steps";
   LogMessage(oss.str(), true);
   initialized_ = true;
   return DEVICE_OK;
}

int XYStage::Shutdown()
{
   initialized_ = false;
   return DEVICE_OK;
}

void XYStage::GetName(char* name) const
{
   CDeviceUtils::CopyLimitedString(name, g_XYStageName);
}

bool XYStage::Busy()
{
   if (!initialized_) return false;
   return hub_->UpdateMotion({ UC2Defaults::XAxID, UC2Defaults::YAxID });
}


int XYStage::SetPositionSteps(long x, long y)
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   std::ostringstream msg;
   msg << "Moving to steps (x = " << x << " ; y = " << y << ")";
   LogMessage(msg.str(), true);

   std::string cmdX;
   std::string cmdY;
   const bool moveX = (hub_->GetPositionSteps(UC2Defaults::XAxID) != x);
   const bool moveY = (hub_->GetPositionSteps(UC2Defaults::YAxID) != y);

   // validate both axes before anything is sent
   if (moveX)
   {
      int retX = hub_->GetUC2Tools().cmdMoveMotorAbs(UC2Defaults::XAxID, x, speedX_, cmdX);
      if (retX != DEVICE_OK)
      {
         SetErrorText(retX, cmdX.c_str());
         return retX;
      }
   }
   if (moveY)
   {
      int retY = hub_->GetUC2Tools().cmdMoveMotorAbs(UC2Defaults::YAxID, y, speedY_, cmdY);
      if (retY != DEVICE_OK)
      {
         SetErrorText(retY, cmdY.c_str());
         return retY;
      }
   }

   if (moveX)
   {
      int ret = hub_->SendMoveCommand(cmdX, UC2Defaults::XAxID, x, speedX_);
      if (ret != DEVICE_OK) return ret;
   }
   if (moveY)
   {
      int ret = hub_->SendMoveCommand(cmdY, UC2Defaults::YAxID, y, speedY_);
      if (ret != DEVICE_OK) return ret;
   }
   return DEVICE_OK;
}

int XYStage::GetPositionSteps(long& x, long& y)
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   x = hub_->GetPositionSteps(UC2Defaults::XAxID);
   y = hub_->GetPositionSteps(UC2Defaults::YAxID);
   return DEVICE_OK;
}

int XYStage::SetRelativePositionSteps(long x, long y)
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   std::ostringstream msg;
   msg << "Moving relative by steps (x = " << x << " ; y = " << y << ")";
   LogMessage(msg.str(), true);

   const long startX = hub_->GetPositionSteps(UC2Defaults::XAxID);
   const long startY = hub_->GetPositionSteps(UC2Defaults::YAxID);
   std::string cmdX;
   std::string cmdY;
   if (x != 0)
   {
      int retX = hub_->GetUC2Tools().cmdMoveMotorRel(UC2Defaults::XAxID, x, speedX_, cmdX);
      if (retX != DEVICE_OK)
      {
         SetErrorText(retX, cmdX.c_str());
         return retX;
      }
   }
   if (y != 0)
   {
      int retY = hub_->GetUC2Tools().cmdMoveMotorRel(UC2Defaults::YAxID, y, speedY_, cmdY);
      if (retY != DEVICE_OK)
      {
         SetErrorText(retY, cmdY.c_str());
         return retY;
      }
   }

   if (x != 0)
   {
      int ret = hub_->SendMoveCommand(cmdX, UC2Defaults::XAxID, startX + x, speedX_);
      if (ret != DEVICE_OK) return ret;
   }
   if (y != 0)
   {
      int ret = hub_->SendMoveCommand(cmdY, UC2Defaults::YAxID, startY + y, speedY_);
      if (ret != DEVICE_OK) return ret;
   }
   return DEVICE_OK;
}

int XYStage::Home()
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   std::string cmdX;
   std::string cmdY;
   int retX = hub_->GetUC2Tools().cmdHome(UC2Defaults::XAxID, homeTimeOutX_, homeSpeedX_, homeDirX_, homePolarityX_, cmdX);
   if (retX != DEVICE_OK)
   {
      SetErrorText(retX, cmdX.c_str());
      return retX;
   }
   int retY = hub_->GetUC2Tools().cmdHome(UC2Defaults::YAxID, homeTimeOutY_, homeSpeedY_, homeDirY_, homePolarityY_, cmdY);
   if (retY != DEVICE_OK)
   {
      SetErrorText(retY, cmdY.c_str());
      return retY;
   }

   int ret = hub_->SendHomingCommand(cmdX, UC2Defaults::XAxID, homeTimeOutX_);
   if (ret != DEVICE_OK) return ret;
   ret = hub_->SendHomingCommand(cmdY, UC2Defaults::YAxID, homeTimeOutY_);
   if (ret != DEVICE_OK) return ret;
   return DEVICE_OK;
}

int XYStage::Stop()
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   std::string cmd;
   hub_->GetUC2Tools().cmdStopMotor(UC2Defaults::XAxID, cmd);
   int retX = hub_->SendJsonCommand(cmd);
   hub_->GetUC2Tools().cmdStopMotor(UC2Defaults::YAxID, cmd);
   int retY = hub_->SendJsonCommand(cmd);
   hub_->StopMotion(UC2Defaults::XAxID);
   hub_->StopMotion(UC2Defaults::YAxID);
   hub_->RequestPositions();
   return retX != DEVICE_OK ? retX : retY;
}

int XYStage::GetStepLimits(long& xMin, long& xMax, long& yMin, long& yMax)
{
   xMin = UC2Defaults::XAxMinPos;
   xMax = UC2Defaults::XAxMaxPos;
   yMin = UC2Defaults::YAxMinPos;
   yMax = UC2Defaults::YAxMaxPos;
   return DEVICE_OK;
}


int XYStage::IsXYStageSequenceable(bool& isSequenceable) const
{
   isSequenceable = false;
   return DEVICE_OK;
}

int XYStage::GetLimitsUm(double& xMin, double& xMax, double& yMin, double& yMax)
{
   long lxMin, lxMax, lyMin, lyMax;
   int ret = GetStepLimits(lxMin, lxMax, lyMin, lyMax);
   if (ret != DEVICE_OK)
      return ret;
   xMin = lxMin * UC2Defaults::XStepSizeUM;
   xMax = lxMax * UC2Defaults::XStepSizeUM;
   yMin = lyMin * UC2Defaults::YStepSizeUM;
   yMax = lyMax * UC2Defaults::YStepSizeUM;
   return DEVICE_OK;
}

int XYStage::SetOrigin()
{
   // TODO (WP4): set the firmware position to 0 via /motor_act "setpos" and shift the limits.
   return DEVICE_OK;
}


int XYStage::OnSpeedX(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleInt(pProp, eAct, speedX_); }
int XYStage::OnSpeedY(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleInt(pProp, eAct, speedY_); }
int XYStage::OnHomeSpeedX(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleInt(pProp, eAct, homeSpeedX_); }
int XYStage::OnHomeSpeedY(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleInt(pProp, eAct, homeSpeedY_); }
int XYStage::OnHomeTimeoutX(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleInt(pProp, eAct, homeTimeOutX_); }
int XYStage::OnHomeTimeoutY(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleInt(pProp, eAct, homeTimeOutY_); }
int XYStage::OnHomePolarityX(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleSign(pProp, eAct, homePolarityX_); }
int XYStage::OnHomePolarityY(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleSign(pProp, eAct, homePolarityY_); }
int XYStage::OnHomeDirectionX(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleSign(pProp, eAct, homeDirX_); }
int XYStage::OnHomeDirectionY(MM::PropertyBase* pProp, MM::ActionType eAct) { return UC2Props::HandleSign(pProp, eAct, homeDirY_); }

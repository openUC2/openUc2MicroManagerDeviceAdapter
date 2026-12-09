#include "ZStage.h"
#include "UC2Hub.h"
#include <sstream>
#include <cmath>
#include "UC2Defaults.h"
#include "UC2PropertyHelpers.h"

ZStage::ZStage() :
   initialized_(false),
   hub_(nullptr),
   z_(UC2Defaults::ZAxID),
   softLimits_(false),
   originUm_(0.0)
{
   SetErrorText(ERR_UC2_NO_HUB, "openUC2 hub not found: load openUC2-Hub and make it the parent of this device");
   UC2Props::CreateAxisPreInitProperties(this, z_, "Z");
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

   UC2Props::CreateAxisProperties(this, z_, "Z");
   UC2Props::CreateOnOffProperty(this, "SoftLimits", softLimits_);

   int ret = hub_->QueryPositions();
   if (ret != DEVICE_OK)
   {
      SetErrorText(ERR_UC2JSON_ERR, "openUC2 Z stage: no answer to the position request");
      return ret == ERR_UC2_NO_ANSWER ? ERR_UC2JSON_ERR : Forward(ret);
   }

   std::ostringstream oss;
   oss << "UC2 Z Stage: stepper " << z_.stepperId << ", initial position z = " << hub_->GetPositionSteps(z_.stepperId) << " steps";
   LogMessage(oss.str(), true);
   hub_->AddPositionListener(this);
   initialized_ = true;
   return DEVICE_OK;
}

int ZStage::Shutdown()
{
   if (hub_)
      hub_->RemovePositionListener(this);
   initialized_ = false;
   return DEVICE_OK;
}

void ZStage::GetName(char* name) const
{
   CDeviceUtils::CopyLimitedString(name, g_ZStageName);
}

int ZStage::Forward(int ret)
{
   char text[MM::MaxStrLength] = { 0 };
   if (ret != DEVICE_OK && hub_ && hub_->GetErrorText(ret, text))
      SetErrorText(ret, text);
   return ret;
}

bool ZStage::Busy()
{
   if (!initialized_) return false;
   return hub_->UpdateMotion({ z_.stepperId });
}

int ZStage::MoveTo(long steps)
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   std::ostringstream msg;
   msg << "Moving to steps z = " << steps;
   LogMessage(msg.str(), true);

   if (softLimits_ && (steps < z_.MinSteps() || steps > z_.MaxSteps()))
   {
      std::ostringstream oss;
      oss << "Z target " << steps * z_.stepUm << " um is outside the soft limits [" << z_.minUm << ", " << z_.maxUm << "] um";
      SetErrorText(ERR_GOAL_POSITION_OUT_OF_BOUNDS, oss.str().c_str());
      return ERR_GOAL_POSITION_OUT_OF_BOUNDS;
   }
   if (hub_->GetPositionSteps(z_.stepperId) == steps)
      return DEVICE_OK;
   return Forward(hub_->Move({ z_.Abs(steps) }));
}

int ZStage::SetPositionSteps(long steps)
{
   return MoveTo(steps);
}

int ZStage::GetPositionSteps(long& steps)
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   steps = hub_->GetPositionSteps(z_.stepperId);
   return DEVICE_OK;
}

int ZStage::SetPositionUm(double z)
{
   return MoveTo(std::lround((z + originUm_) / z_.stepUm));
}

int ZStage::GetPositionUm(double& z)
{
   long steps = 0;
   int ret = GetPositionSteps(steps);
   if (ret != DEVICE_OK)
      return ret;
   z = steps * z_.stepUm - originUm_;
   return DEVICE_OK;
}

int ZStage::SetRelativePositionUm(double dz)
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   const long d = std::lround(dz / z_.stepUm);
   if (d == 0) return DEVICE_OK;
   return MoveTo(hub_->GetPositionSteps(z_.stepperId) + d);
}

int ZStage::SetAdapterOriginUm(double z)
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   originUm_ = hub_->GetPositionSteps(z_.stepperId) * z_.stepUm - z;
   return DEVICE_OK;
}

int ZStage::Home()
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   return Forward(hub_->Home(z_.stepperId, z_.homeTimeout, z_.homeSpeed, z_.homeDirection, z_.homePolarity));
}

int ZStage::Stop()
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   return Forward(hub_->Stop({ z_.stepperId }));
}

int ZStage::GetLimits(double& min, double& max)
{
   min = z_.minUm - originUm_;
   max = z_.maxUm - originUm_;
   return DEVICE_OK;
}

/// Sets the firmware's position counter to 0
int ZStage::SetOrigin()
{
   if (!initialized_) return DEVICE_NOT_CONNECTED;
   int ret = Forward(hub_->SetPositions({ { z_.stepperId, 0L } }));
   if (ret == DEVICE_OK)
      originUm_ = 0.0;
   return ret;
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

void ZStage::OnUC2PositionsChanged()
{
   if (!initialized_ || !hub_) return;
   OnStagePositionChanged(hub_->GetPositionSteps(z_.stepperId) * z_.stepUm - originUm_);
}

#pragma once
#include "MMDevice.h"
#include "DeviceBase.h"
#include <string>

// Small helpers for property action handlers shared by the openUC2 devices.
namespace UC2Props {

   // Integer property backed by an int member
   inline int HandleInt(MM::PropertyBase* pProp, MM::ActionType eAct, int& value)
   {
      if (eAct == MM::BeforeGet)
      {
         pProp->Set(static_cast<long>(value));
      }
      else if (eAct == MM::AfterSet)
      {
         long val;
         pProp->Get(val);
         value = static_cast<int>(val);
      }
      return DEVICE_OK;
   }

   // "POS" / "NEG" property backed by an int member (POS <-> 1, NEG <-> -1)
   inline int HandleSign(MM::PropertyBase* pProp, MM::ActionType eAct, int& value)
   {
      if (eAct == MM::BeforeGet)
      {
         pProp->Set(value >= 0 ? "POS" : "NEG");
      }
      else if (eAct == MM::AfterSet)
      {
         std::string val;
         pProp->Get(val);
         value = (val == "POS") ? 1 : -1;
      }
      return DEVICE_OK;
   }
}

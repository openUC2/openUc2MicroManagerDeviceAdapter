#include <string>
#include <vector>
#include <sstream>
#include <cstdlib>
#include <cerrno>
#include <climits>
#include "UC2Tools.h"
#include "UC2Defaults.h"


    // Indidcate succes in send command:   {"qid":0,"success":0}
    // Indicate Motion Done:
    // {"steppers":[{"stepperid":2,"position":0,"isDone":0}],"qid":0}
    // Indicate Get Position
    // {"motor":{"steppers":[{"stepperid":0,"position":3000},{"stepperid":1,"position":-5335},{"stepperid":2,"position":0},{"stepperid":3,"position":0}]},"qid":0}
    // Indicate Get all Motor info
    // {"motor":{"steppers":[   {"stepperid":0,"position":3000,"isActivated":1,"trigOff":0,"trigPer":-1,"trigPin":-1,"isStop":0,"isDualAxisZ":0},        {"stepperid":1,"position":-5335,"isActivated":1,"trigOff":0,"trigPer":-1,"trigPin":-1,"isStop":0,"isDualAxisZ":0},        {"stepperid":2,"position":0,"isActivated":1,"trigOff":0,"trigPer":-1,"trigPin":-1,"isStop":0,"isDualAxisZ":0}, {"stepperid":3,"position":0,"isActivated":1,"trigOff":0,"trigPer":-1,"trigPin":-1,"isStop":0,"isDualAxisZ":0}]},"qid":0}
    // Indicate laser get
    // {"laser":{"LASER1pin":12,"LASER2pin":4,"LASER3pin":2,"LASER1val":0,"LASER2val":22,"LASER3val":0}}
    // indicate state
    // {"state":{"identifier_name":"UC2_Feather","identifier_id":"V2.0","identifier_date":"Mar  9 202520:25:00","identifier_author":"BD","IDENTIFIER_NAME":"uc2-esp","configIsSet":0,"pindef":"UC2_3","I2C_SLAVE":0},"qid":0}


    // repsonses after Homing (note: the second one carries qid -1, it is a notification, not an answer)
    //    {"home":{"steppers":{"axis":2,"pos":0,"isDone":1}},"qid":0,"qid":0}
    //  {"steppers":[{"stepperid":2,"position":0,"isDone":1}],"qid":-1}

    // command for laser on / off {"task": "/laser_act", "LASERid": 0, "LASERval": 0}  val > 0 laser on <1024
    // command for home stepper  {"task":"/home_act","home":{"steppers":[{"stepperid":2,"timeout":20000,"speed":15000,"direction":-1,"endstoppolarity":0}]}}
    // command for stop stepper {"task":"/motor_act","motor":{"steppers":[{"stepperid":1,"isstop":1}]}}
    // command for get position {"task":"/motor_get", "position" : 1 }
    // command for all motor info {"task":"/motor_get"}
    // command for getting state info (for firmware) {"task":"/state_get", "state" : 1 }

/// <summary>
/// If more than 4 lasers or more than 4 steppers are used: that has to be set up in here
/// </summary>
UC2Tools::UC2Tools() :
    steppers_{ stepperFactory(0), stepperFactory(1), stepperFactory(2), stepperFactory(3) },  // note: Id  is always postiion in list!
    lasers_{ Laser(0),Laser(1) ,Laser(2) ,Laser(3) },  // up to 4 lasers Note: Not used now, but prepared for future saving properties
    isSuccess_(false)
{}

returnState UC2Tools::parseJSon(const std::string& json) {

    if (json.empty()) return EMPTY;

    std::string firstKey;
    int iVal = -1;

    // no key for indication
    if (!extractFirstKey(json, firstKey)) return JSON_CORRUPT;

    // laser update (comes with or without qid)
    if (firstKey == "laser")
    {
        updateLaser(json);
        return LASER;
    }

    // position info or all information or stepper is done.
    // The qid is not checked: the adapter does not tag its requests yet, and status notifications
    // (e.g. the end of a homing run) arrive with qid -1.
    if (firstKey == "motor" || firstKey == "steppers")
    {
        std::vector<std::string> stepperEls;
        if (!extractElementList(json, stepperEls)) return JSON_CORRUPT;
        for (const std::string& s : stepperEls)
        {
            updateStepper(s);
        }
        return MOTOR;
    }

    if (firstKey == "home")
    {
        updateHome(json);
        return HOME;
    }

    // state and check if firmware is correct
    if (firstKey == "state")
    {
        return updateState(json);
    }

    // success indicator
    if (extractIntValue(json, "success", iVal))
    {
        isSuccess_ = (iVal == 0);
        return MESSAGE_SUCCESS;
    }

    return UNKNOWN;
}

int UC2Tools::checkSpeed(int stepperId, int speed, const char* what, std::string& err) const
{
    std::ostringstream oss;
    if (speed > steppers_[stepperId].maxSpeed)
    {
        oss << what << " ERROR AXIS " << stepperId << ": SPEED " << speed << " TOO LARGE (max. " << steppers_[stepperId].maxSpeed << ")";
        err = oss.str();
        return ERR_SPEED_TOO_LARGE;
    }
    if (speed < steppers_[stepperId].minSpeed)
    {
        oss << what << " ERROR AXIS " << stepperId << ": SPEED " << speed << " TOO SMALL (min. " << steppers_[stepperId].minSpeed << ")";
        err = oss.str();
        return ERR_SPEED_TOO_SMALL;
    }
    return 0;
}

int UC2Tools::checkTarget(int stepperId, long target, std::string& err) const
{
    std::ostringstream oss;
    if (target < steppers_[stepperId].minPos)
    {
        oss << "MOTION ERROR AXIS " << stepperId << ": GOAL POSITION TOO SMALL (min. is " << steppers_[stepperId].minPos << " but goal is " << target << ")";
        err = oss.str();
        return ERR_GOAL_POSITION_OUT_OF_BOUNDS;
    }
    if (target > steppers_[stepperId].maxPos)
    {
        oss << "MOTION ERROR AXIS " << stepperId << ": GOAL POSITION TOO LARGE (max. is " << steppers_[stepperId].maxPos << " but goal is " << target << ")";
        err = oss.str();
        return ERR_GOAL_POSITION_OUT_OF_BOUNDS;
    }
    return 0;
}

/// <summary>
/// Command for homing one axis
/// </summary>
/// <returns>0,ERR_SPEED_TOO_LARGE,ERR_SPEED_TOO_SMALL</returns>
int UC2Tools::cmdHome(int stepperId, int timeOut, int speed, int direction, int polarity, std::string& cmd) const
{
    int ret = checkSpeed(stepperId, speed, "HOMING", cmd);
    if (ret != 0) return ret;

    const int dir = (direction >= 0) ? 1 : -1;
    const int pol = (polarity > 0) ? 1 : 0;

    std::ostringstream oss;
    oss << "{\"task\":\"/home_act\",\"home\":{\"steppers\":[{";
    oss << "\"stepperid\":" << stepperId << ",";
    oss << "\"timeout\":" << timeOut << ",";
    oss << "\"speed\":" << speed << ",";
    oss << "\"direction\":" << dir << ",";
    oss << "\"endstoppolarity\":" << pol << "}]}}";
    cmd = oss.str();
    return 0;
}

int UC2Tools::cmdFirmWareInfo(std::string& cmd) const {
    cmd = "{\"task\":\"/state_get\", \"state\" : 1}";
    return 0;
}


/// <summary>
/// Command for setting a laser
/// </summary>
int UC2Tools::cmdSetLaser(int laserId, int value, std::string& cmd) const {
    if (value < UC2Defaults::minLaserPower) value = UC2Defaults::minLaserPower;
    if (value > UC2Defaults::maxLaserPower) value = UC2Defaults::maxLaserPower;
    std::ostringstream oss;
    oss << "{\"task\":\"/laser_act\",\"LASERid\": " << laserId << ", \"LASERval\": " << value << "}";
    cmd = oss.str();
    return 0;
}

/// <summary>
/// Moves motor to abs position
/// </summary>
/// <returns>0,ERR_SPEED_TOO_LARGE,ERR_SPEED_TOO_SMALL, ERR_GOAL_POSITION_OUT_OF_BOUNDS</returns>
int UC2Tools::cmdMoveMotorAbs(int stepperId, long position, int speed, std::string& cmd) const {
    speed = std::abs(speed);
    int ret = checkSpeed(stepperId, speed, "MOTION", cmd);
    if (ret != 0) return ret;
    ret = checkTarget(stepperId, position, cmd);
    if (ret != 0) return ret;

    const int isAc = (steppers_[stepperId].isAccel != 0) ? 1 : 0;
    std::ostringstream oss;
    oss << "{\"task\":\"/motor_act\",\"motor\":{\"steppers\":[{\"stepperid\":" << stepperId << ", \"position\":" << position << ", \"speed\":" << speed << ", \"isabs\":1, \"isaccel\" : " << isAc << "}] }}";
    cmd = oss.str();
    return 0;
}

/// <summary>
/// Moves motor by a relative distance
/// </summary>
/// <returns>0,ERR_SPEED_TOO_LARGE,ERR_SPEED_TOO_SMALL, ERR_GOAL_POSITION_OUT_OF_BOUNDS</returns>
int UC2Tools::cmdMoveMotorRel(int stepperId, long distance, int speed, std::string& cmd) const {
    speed = std::abs(speed);
    int ret = checkSpeed(stepperId, speed, "MOTION", cmd);
    if (ret != 0) return ret;
    ret = checkTarget(stepperId, steppers_[stepperId].position + distance, cmd);
    if (ret != 0) return ret;

    const int isAc = (steppers_[stepperId].isAccel != 0) ? 1 : 0;
    std::ostringstream oss;
    oss << "{\"task\":\"/motor_act\",\"motor\":{\"steppers\":[{\"stepperid\":" << stepperId << ", \"position\":" << distance << ", \"speed\":" << speed << ", \"isabs\":0, \"isaccel\" : " << isAc << "}] }}";
    cmd = oss.str();
    return 0;
}

/// <summary>
/// moves infinity negative
/// </summary>
/// <returns>0,ERR_SPEED_TOO_LARGE,ERR_SPEED_TOO_SMALL</returns>
int UC2Tools::cmdMoveMotorInfNeg(int stepperId, int speed, std::string& cmd) const
{
    speed = std::abs(speed);
    int ret = checkSpeed(stepperId, speed, "MOTION", cmd);
    if (ret != 0) return ret;
    const int isAc = (steppers_[stepperId].isAccel != 0) ? 1 : 0;
    std::ostringstream oss;
    oss << "{\"task\":\"/motor_act\",\"motor\":{\"steppers\":[{\"stepperid\":" << stepperId << ", \"isforever\":1, \"speed\":" << -1 * speed << ", \"isabs\":0, \"isaccel\" : " << isAc << "}] }}";
    cmd = oss.str();
    return 0;
}

/// <summary>
/// moves infinity positive
/// </summary>
/// <returns>0,ERR_SPEED_TOO_LARGE,ERR_SPEED_TOO_SMALL</returns>
int UC2Tools::cmdMoveMotorInfPos(int stepperId, int speed, std::string& cmd) const
{
    speed = std::abs(speed);
    int ret = checkSpeed(stepperId, speed, "MOTION", cmd);
    if (ret != 0) return ret;
    const int isAc = (steppers_[stepperId].isAccel != 0) ? 1 : 0;
    std::ostringstream oss;
    oss << "{\"task\":\"/motor_act\",\"motor\":{\"steppers\":[{\"stepperid\":" << stepperId << ", \"isforever\":1, \"speed\":" << speed << ", \"isabs\":0, \"isaccel\" : " << isAc << "}] }}";
    cmd = oss.str();
    return 0;
}

/// <summary>
/// Stops motor
/// </summary>
int UC2Tools::cmdStopMotor(int stepperId, std::string& cmd) const {
    std::ostringstream oss;
    oss << "{\"task\":\"/motor_act\",\"motor\":{\"steppers\":[{\"stepperid\":" << stepperId << ", \"isstop\":1 }] }}";
    cmd = oss.str();
    return 0;
}

/// <summary>
/// Get command for getting all stepper positions
/// </summary>
int UC2Tools::cmdGetPos(std::string& cmd) const {
    cmd = "{\"task\":\"/motor_get\", \"position\" : 1 }";
    return 0;
}

/// <summary>
///  command for all motor informaiton
/// </summary>
int UC2Tools::cmdMotorInfo(std::string& cmd)  const {
    cmd = "{\"task\":\"/motor_get\"}";
    return 0;
}


/// <summary>
/// Extracts the string value of "Key". returns true if key was found, else false
/// </summary>
bool UC2Tools::extractStringValue(const std::string& text, const std::string& key, std::string& value) {
    size_t pos = text.find("\"" + key + "\"");
    if (pos == std::string::npos) return false;
    pos = text.find(':', pos + key.length() + 2);
    if (pos == std::string::npos) return false;
    size_t start = text.find_first_not_of(" \t", pos + 1);
    if (start == std::string::npos || text[start] != '"') return false;   // value is not a string
    size_t end = text.find('"', start + 1);
    if (end == std::string::npos) return false;
    value = text.substr(start + 1, end - start - 1);
    return true;
}


std::string UC2Tools::returnStateToString(returnState state) {
    switch (state) {
    case UNKNOWN:           return "UNKNOWN";
    case WRONG_QID:         return "WRONG_QID";
    case JSON_CORRUPT:      return "JSON_CORRUPT";
    case FIRMWARE_INVALID:  return "FIRMWARE_INVALID";
    case FIRMWARE_VALID:    return "FIRMWARE_VALID";
    case LASER:             return "LASER";
    case MOTOR:             return "MOTOR";
    case HOME:              return "HOME";
    case MESSAGE_SUCCESS:   return "MESSAGE_SUCCESS";
    case EMPTY:             return "EMPTY";
    default:                return "INVALID_STATE";
    }
}

/// <summary>
/// extracts an integer value. Returns false if the key is missing or the value is not a number.
/// Never throws.
/// </summary>
bool UC2Tools::extractLongValue(const std::string& text, const std::string& key, long& value) {
    size_t pos = text.find("\"" + key + "\"");
    if (pos == std::string::npos) return false;
    pos = text.find(':', pos + key.length() + 2);
    if (pos == std::string::npos) return false;
    size_t start = text.find_first_not_of(" \t", pos + 1);
    if (start == std::string::npos) return false;

    const char* begin = text.c_str() + start;
    char* end = nullptr;
    errno = 0;
    long v = std::strtol(begin, &end, 10);
    if (end == begin || errno == ERANGE) return false;
    value = v;
    return true;
}

bool UC2Tools::extractIntValue(const std::string& text, const std::string& key, int& value) {
    long v = 0;
    if (!extractLongValue(text, key, v)) return false;
    if (v < INT_MIN || v > INT_MAX) return false;
    value = static_cast<int>(v);
    return true;
}

/// <summary>
/// Find the first key of the text
/// </summary>
bool UC2Tools::extractFirstKey(const std::string& text, std::string& key)
{
    size_t pos = text.find('"');
    if (pos == std::string::npos) return false;
    size_t start = pos + 1;
    size_t end = text.find('"', start);
    if (end == std::string::npos) return false;
    key = text.substr(start, end - start);
    return true;
}

/// <summary>
/// Extracts the {...} elements of the first [] list and saves them in elements. if no [] returns false -> no nested lists!
/// </summary>
bool UC2Tools::extractElementList(const std::string& text, std::vector<std::string>& elements)
{
    size_t start = text.find('[');
    if (start == std::string::npos) return false;
    size_t end = text.find(']', start);
    if (end == std::string::npos || end <= start + 1) return false;
    std::string listPart = text.substr(start + 1, end - start - 1);
    elements.clear();
    size_t pos = 0;

    while (pos < listPart.length())
    {
        pos = listPart.find('{', pos);
        if (pos == std::string::npos) break;
        size_t posE = listPart.find('}', pos);
        if (posE == std::string::npos) break;
        elements.push_back(listPart.substr(pos, posE - pos + 1));
        pos = posE + 1;
    }
    return true;
}

/// <summary>
/// Updates a stepper from vector stepper with all that was found in the json string
/// returns false if no stepper was updated
/// </summary>
bool UC2Tools::updateStepper(const std::string& jsonString)
{
    //{"stepperid":0, "position" : 3000, "isActivated" : 1, "trigOff" : 0, "trigPer" : -1, "trigPin" : -1, "isStop" : 0, "isDualAxisZ" : 0},
    //{"stepperid":2,"position":0,"isDone":0}]
    int id = -1;
    int ival = -1;
    long lval = -1;
    if (!extractIntValue(jsonString, "stepperid", id)) return false;
    if (!IsValidStepper(id)) return false;

    Stepper& s = steppers_[id];
    if (extractLongValue(jsonString, "position", lval)) { s.position = lval; ++s.positionUpdates; }
    if (extractIntValue(jsonString, "isActivated", ival)) s.isActivated = ival == 1;
    if (extractIntValue(jsonString, "trigOff", ival)) s.trigOff = ival;
    if (extractIntValue(jsonString, "trigPer", ival)) s.trigPer = ival;
    if (extractIntValue(jsonString, "trigPin", ival)) s.trigPin = ival;
    if (extractIntValue(jsonString, "isDualAxisZ", ival)) s.isDualAxisZ = ival == 1;
    // isDone:0 is only the acknowledgement of a new move; only isDone:1 ends it
    if (extractIntValue(jsonString, "isDone", ival) && ival == 1) s.isMoving = false;

    // TODO: as soon as end switch triggering is available, implement it here!
    return true;
}

bool UC2Tools::updateHome(const std::string& jsonString)
{
    // {"home":{"steppers":{"axis":2,"pos":0,"isDone":1}},"qid":0}
    int id = -1;
    int ival = -1;
    long lval = 0;
    if (!extractIntValue(jsonString, "axis", id)) return false;
    if (!IsValidStepper(id)) return false;
    Stepper& s = steppers_[id];
    if (extractLongValue(jsonString, "pos", lval)) { s.position = lval; ++s.positionUpdates; }
    if (extractIntValue(jsonString, "isDone", ival) && ival == 1) s.isMoving = false;
    return true;
}

/// <summary>
/// Updates the laser cache with all that was found in the json string
/// returns false if nothing was updated
/// </summary>
bool UC2Tools::updateLaser(const std::string& jsonString)
{
    // Possible values sets (10.05.25)
    // Indicate laser get {"laser":{"LASER1pin":12,"LASER2pin":4,"LASER3pin":2,"LASER1val":0,"LASER2val":22,"LASER3val":0}}
    bool updated = false;
    int ival = -1;
    const char* pinKeys[] = { "LASER1pin", "LASER2pin", "LASER3pin", "LASER4pin" };
    const char* valKeys[] = { "LASER1val", "LASER2val", "LASER3val", "LASER4val" };
    for (size_t i = 0; i < lasers_.size() && i < 4; ++i)
    {
        if (extractIntValue(jsonString, pinKeys[i], ival)) { lasers_[i].Pin = ival; updated = true; }
        if (extractIntValue(jsonString, valKeys[i], ival)) { lasers_[i].Val = ival; updated = true; }
    }
    return updated;
}


/// <summary>
/// Reads the firmware identification and checks it against the defaults
/// </summary>
returnState UC2Tools::updateState(const std::string& jsonString)
{
    // Possible set {"state":{"identifier_name":"UC2_Feather","identifier_id":"V2.0","identifier_date":"Mar  9 202520:25:00","identifier_author":"BD","IDENTIFIER_NAME":"uc2-esp","configIsSet":0,"pindef":"UC2_3","I2C_SLAVE":0},"qid":0}
    std::string sVal;
    if (!extractStringValue(jsonString, "identifier_name", sVal)) return UNKNOWN;
    fwName_ = sVal;
    std::string version;
    if (extractStringValue(jsonString, "identifier_version", version) ||
        extractStringValue(jsonString, "identifier_id", version))
    {
        fwVersion_ = version;
    }
    if (fwName_ != UC2Defaults::StateIdentName) return FIRMWARE_INVALID;
    return FIRMWARE_VALID;
}


/// <summary>
/// Factory class for stepper
/// </summary>
Stepper UC2Tools::stepperFactory(int id)
{
    switch (id)
    {
        case UC2Defaults::XAxID: return { id, UC2Defaults::XAxIsAccel, UC2Defaults::XAxMaxSpeed, UC2Defaults::XAxMinSpeed, UC2Defaults::XAxMaxPos, UC2Defaults::XAxMinPos, UC2Defaults::XAxHomingDirection, UC2Defaults::XAxHomingTimeOut, UC2Defaults::XAxHomingSpeed, UC2Defaults::XAxHomingEndStopPolarity, UC2Defaults::XStepSizeUM };
        case UC2Defaults::YAxID: return { id, UC2Defaults::YAxIsAccel, UC2Defaults::YAxMaxSpeed, UC2Defaults::YAxMinSpeed, UC2Defaults::YAxMaxPos, UC2Defaults::YAxMinPos, UC2Defaults::YAxHomingDirection, UC2Defaults::YAxHomingTimeOut, UC2Defaults::YAxHomingSpeed, UC2Defaults::YAxHomingEndStopPolarity, UC2Defaults::YStepSizeUM };
        case UC2Defaults::ZAxID: return { id, UC2Defaults::ZAxIsAccel, UC2Defaults::ZAxMaxSpeed, UC2Defaults::ZAxMinSpeed, UC2Defaults::ZAxMaxPos, UC2Defaults::ZAxMinPos, UC2Defaults::ZAxHomingDirection, UC2Defaults::ZAxHomingTimeOut, UC2Defaults::ZAxHomingSpeed, UC2Defaults::ZAxHomingEndStopPolarity, UC2Defaults::ZStepSizeUM };
        default: return { id, UC2Defaults::dAxIsAccel, UC2Defaults::dAxMaxSpeed, UC2Defaults::dAxMinSpeed, UC2Defaults::dAxMaxPos, UC2Defaults::dAxMinPos, UC2Defaults::dAxHomingDirection, UC2Defaults::dAxHomingTimeOut, UC2Defaults::dAxHomingSpeed, UC2Defaults::dAxHomingEndStopPolarity, UC2Defaults::dStepSizeUM };
    }
}

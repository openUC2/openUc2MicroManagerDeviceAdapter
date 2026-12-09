#pragma once
#include <string>
#include <vector>
#include <chrono>


//////////////////////////////////////////////////
///                                            ///
///	Developped by Christian Karras, April 2025 ///
///                                            ///
//////////////////////////////////////////////////

/// <summary>
/// Struct for managing steppers
/// </summary>
struct Stepper {
    const int stepperid = 0;
    long position = 0;
    int trigOff = 0;
    int trigPer = -1;
    int trigPin = -1;

    bool isDualAxisZ = false;
    bool isActivated = false;
    const int isAccel;
    const int maxSpeed;
    const int minSpeed;
    const long maxPos;
    const long minPos;
    const int homingDirection;
    const int homingTimeOut;
    const int homingSpeed;
    const int homingEndStopPolarity;
    const double stepSizeUM;

    // these are specific flags for the MM control
    bool isEndSwitchTriggered = false;
    bool isMoving = false;

    // Motion supervision (see UC2Hub::UpdateMotion)
    bool hasTarget = false;          // false while homing / moving forever
    long target = 0;
    double expectedMs = 0;           // expected duration of the current move
    double hardTimeoutMs = 0;        // move is given up after this time
    std::chrono::steady_clock::time_point moveStart{};
    std::chrono::steady_clock::time_point lastPoll{};
    long lastPolledPos = 0;
    unsigned long positionUpdates = 0;    // incremented whenever the firmware reports a position
    unsigned long lastPolledUpdates = 0;
    int stableCount = 0;

    Stepper(int id, int isAcc, int maxSpeed, int minSpeed, long maxPos, long minPos, int homingDirection, int homingTimeOut, int homingSpeed, int homingEndStopPol, double stepSizeUm) :stepperid(id),
        isAccel(isAcc),
        maxSpeed(maxSpeed),
        minSpeed(minSpeed),
        maxPos(maxPos),
        minPos(minPos),
        homingDirection(homingDirection),
        homingTimeOut(homingTimeOut),
        homingSpeed(homingSpeed),
        homingEndStopPolarity(homingEndStopPol),
        stepSizeUM(stepSizeUm)
    {}
};

/// <summary>
/// Struct for managing lasers - Not used currently, but can be used in future to manage properties such as e.g. laser pin
/// </summary>
struct Laser {
    const int laserid = 0;
    int Val = 0;
    int Pin = 0;
    Laser(int id) :laserid(id)
    {}
};




enum returnState
{
    UNKNOWN,
    EMPTY,
    WRONG_QID,
    JSON_CORRUPT,
    FIRMWARE_INVALID,
    FIRMWARE_VALID,
    LASER,
    MOTOR,
    HOME,
    MESSAGE_SUCCESS
};

class UC2Tools {
public:
    static constexpr int NumSteppers = 4;

    UC2Tools();
    /// <summary>
    /// Command for homing one axis
    /// </summary>
    /// <param name="direction">>= 0: positive, < 0: negative</param>
    /// <param name="polarity">>= 1: endstop polarity 1, otherwise 0</param>
    /// <returns>0, ERR_SPEED_TOO_LARGE or ERR_SPEED_TOO_SMALL</returns>
    int cmdHome(int stepperId, int timeOut, int speed, int direction, int polarity, std::string& cmd) const;

    /// <summary>
    /// Command for setting a laser
    /// </summary>
    /// <param name="laserId">Id </param>
    /// <param name="value">should be between >=0 and <=1024. If == 0 -> laser is off</param>
    int cmdSetLaser(int laserId, int value, std::string& cmd) const;

    /// <summary>
    /// Stops motor
    /// </summary>
    int cmdStopMotor(int stepperId, std::string& cmd) const;

    /// <summary>
    /// Move motor relative
    /// </summary>
    /// <returns>0 or ERR_SPEED_TOO_LARGE or ERR_SPEED_TOO_SMALL or ERR_GOAL_POSITION_OUT_OF_BOUNDS</returns>
    int cmdMoveMotorRel(int stepperId, long distance, int speed, std::string& cmd) const;

    /// <summary>
    /// Move motor absolute
    /// </summary>
    /// <returns>0 or ERR_SPEED_TOO_LARGE or ERR_SPEED_TOO_SMALL or ERR_GOAL_POSITION_OUT_OF_BOUNDS</returns>
    int cmdMoveMotorAbs(int stepperId, long position, int speed, std::string& cmd) const;

    /// <summary>
    /// Get command for getting all stepper positions
    /// </summary>
    int cmdGetPos(std::string& cmd) const;

    /// <summary>
    ///  command for all motor informaiton
    /// </summary>
    int cmdMotorInfo(std::string& cmd) const;

    /// <summary>
    ///  command for Firmware information -> returns state
    /// </summary>
    int cmdFirmWareInfo(std::string& cmd) const;

    /// <summary>
    /// Moves forever neg
    /// </summary>
    /// <returns>0 or ERR_SPEED_TOO_LARGE</returns>
    int cmdMoveMotorInfNeg(int stepperId, int speed, std::string& cmd) const;

    /// <summary>
    /// Moves forever pos
    /// </summary>
    /// <returns>0 or ERR_SPEED_TOO_LARGE</returns>
    int cmdMoveMotorInfPos(int stepperId, int speed, std::string& cmd) const;

    /// <summary>
    /// analyzses the json string and returns the type of UC2 JSon Response. Updates state, lasers and steppers.
    /// Never throws.
    /// </summary>
    returnState parseJSon(const std::string& JsonString);

    static std::string returnStateToString(returnState state);

    static bool IsValidStepper(int idx) { return idx >= 0 && idx < NumSteppers; }

    // Getter/Setter
    const Stepper& GetStepper(int idx) const { return steppers_[idx]; }
    Stepper& GetStepperMutable(int idx) { return steppers_[idx]; }
    const Laser& GetLaser(int idx) const { return lasers_[idx]; }
    long GetPos(int idx) const { return steppers_[idx].position; }
    bool IsSuccess() const { return isSuccess_; }
    const std::string& GetFirmwareName() const { return fwName_; }
    const std::string& GetFirmwareVersion() const { return fwVersion_; }

private:
    std::vector<Stepper> steppers_;
    std::vector<Laser> lasers_;

    static Stepper stepperFactory(int id);

    bool isSuccess_;
    std::string fwName_;
    std::string fwVersion_;

    int checkSpeed(int stepperId, int speed, const char* what, std::string& err) const;
    int checkTarget(int stepperId, long target, std::string& err) const;

    static bool extractStringValue(const std::string& text, const std::string& key, std::string& value);
    static bool extractIntValue(const std::string& text, const std::string& key, int& value);
    static bool extractLongValue(const std::string& text, const std::string& key, long& value);
    static bool extractFirstKey(const std::string& text, std::string& key);
    static bool extractElementList(const std::string& text, std::vector<std::string>& elements);

    /// <summary>
    /// returns true if updated
    /// </summary>
    bool updateStepper(const std::string& jsonString);

    /// <summary>
    /// handles {"home":{"steppers":{"axis":2,"pos":0,"isDone":1}}}; returns true if a stepper was updated
    /// </summary>
    bool updateHome(const std::string& jsonString);

    /// <summary>
    /// returns true if updated
    /// </summary>
    bool updateLaser(const std::string& jsonString);

    /// <summary>
    /// Reads the firmware identification. Returns FIRMWARE_VALID / FIRMWARE_INVALID,
    /// or UNKNOWN if the "state" message carries no identification (e.g. {"state":"done"}).
    /// </summary>
    returnState updateState(const std::string& jsonString);
};

/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "isp/SoftIsp.h"
#include "v4l2/Controls.h"

namespace aidl::android::hardware::camera::mainline {

// Contrast auto focus for the software ISP: moves the lens
// (V4L2_CID_FOCUS_ABSOLUTE) through its range, and back to where the frames
// were sharpest. Without a clear maximum (darkness, a blank wall) the lens
// goes to its rest position, far focus.
//
// Implements the AF state machine of ANDROID_CONTROL_AF_STATE for the modes
// OFF, AUTO and both CONTINUOUS ones. In these, a scan starts with the first
// request, and when the scene has changed.
class AutoFocus {
  public:
    // Lens positions tried by a scan.
    static constexpr int kSteps = 12;
    // Frames that still show the previous lens position after a move, and
    // after a long one.
    static constexpr int kSettleFrames = 2;
    static constexpr int kLongSettleFrames = 4;
    // Frames exposure gets to settle before the first scan.
    static constexpr int kStartFrames = 12;
    // The sharpest frame has to be sharper than the average one by this
    // factor.
    static constexpr double kMinPeak = 1.12;
    // The scene has changed when the sharpness or the luminance differ from
    // those after the scan by this factor, for so many frames.
    static constexpr double kSceneChange = 1.5;
    static constexpr int kSceneChangeFrames = 20;

    // Limits of the lens positions, where known.
    struct Limits {
        std::optional<int> far;
        std::optional<int> near;
    };

    // `lens` may be null: then AF stays inactive.
    explicit AutoFocus(ControlDevice* lens) : AutoFocus(lens, Limits()) {}
    AutoFocus(ControlDevice* lens, const Limits& limits) : lens_(lens), limits_(limits) {}

    // When streaming starts.
    void Start();

    // The AF settings of the next frame's request: ANDROID_CONTROL_AF_MODE
    // and ANDROID_CONTROL_AF_TRIGGER.
    void SetRequest(uint8_t mode, uint8_t trigger);

    // Feeds the statistics of a frame.
    void Update(const IspStats& stats);

    // ANDROID_CONTROL_AF_STATE.
    uint8_t state() const { return state_; }
    bool moving() const { return scanning_ || settle_frames_ > 0; }
    int32_t position() const { return position_; }

  private:
    bool continuous() const;
    void StartScan(uint8_t state);
    void FinishScan();
    void StopScan();
    void Move(int32_t position);

    ControlDevice* const lens_;
    const Limits limits_;
    std::optional<ControlRange> range_;
    int32_t position_ = 0;
    uint8_t mode_ = 0;
    uint8_t state_ = 0;

    int settle_frames_ = 0;
    bool scanning_ = false;
    // Lock once the current scan is done (triggered during a passive scan).
    bool lock_after_scan_ = false;
    std::vector<double> scan_;

    // After a scan: what the scene looked like, taken from the next frame.
    bool reference_wanted_ = false;
    double reference_sharpness_ = 0.0;
    double reference_luminance_ = 0.0;
    int changed_frames_ = 0;
};

}  // namespace aidl::android::hardware::camera::mainline

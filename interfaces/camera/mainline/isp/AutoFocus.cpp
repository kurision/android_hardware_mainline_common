/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Isp"

#include "isp/AutoFocus.h"

#include <linux/videodev2.h>
#include <system/camera_metadata.h>

#include <algorithm>
#include <cmath>
#include <numeric>

#include <android-base/logging.h>

namespace aidl::android::hardware::camera::mainline {

namespace {

bool Differs(double a, double b, double factor) {
    constexpr double kTiny = 1e-4;
    a = std::max(a, kTiny);
    b = std::max(b, kTiny);
    return a > b * factor || b > a * factor;
}

}  // namespace

void AutoFocus::Start() {
    range_.reset();
    StopScan();
    state_ = ANDROID_CONTROL_AF_STATE_INACTIVE;
    mode_ = ANDROID_CONTROL_AF_MODE_OFF;
    if (lens_ == nullptr) return;
    range_ = lens_->GetControlRange(V4L2_CID_FOCUS_ABSOLUTE);
    if (range_.has_value()) {
        range_->minimum = std::max(range_->minimum, limits_.far.value_or(range_->minimum));
        range_->maximum = std::min(range_->maximum, limits_.near.value_or(range_->maximum));
    }
    if (!range_.has_value() || range_->maximum <= range_->minimum) {
        range_.reset();
        return;
    }
    position_ = lens_->GetControl(V4L2_CID_FOCUS_ABSOLUTE).value_or(range_->minimum);
    settle_frames_ = kStartFrames;
}

bool AutoFocus::continuous() const {
    return mode_ == ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE ||
           mode_ == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO;
}

void AutoFocus::SetRequest(uint8_t mode, uint8_t trigger) {
    if (!range_.has_value()) return;
    if (mode != mode_) {
        const bool was_continuous = continuous();
        mode_ = mode;
        // From one continuous mode to the other nothing changes.
        if (!was_continuous || !continuous()) {
            StopScan();
            state_ = ANDROID_CONTROL_AF_STATE_INACTIVE;
        }
    }
    if (mode_ == ANDROID_CONTROL_AF_MODE_OFF) return;

    if (trigger == ANDROID_CONTROL_AF_TRIGGER_CANCEL) {
        StopScan();
        state_ = ANDROID_CONTROL_AF_STATE_INACTIVE;
    } else if (trigger == ANDROID_CONTROL_AF_TRIGGER_START) {
        switch (state_) {
            case ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN:
                lock_after_scan_ = true;
                break;
            case ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED:
                state_ = ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED;
                break;
            case ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED:
                state_ = ANDROID_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
                break;
            case ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN:
                break;
            default:
                if (continuous()) {
                    if (state_ != ANDROID_CONTROL_AF_STATE_INACTIVE) break;
                    StartScan(ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN);
                    lock_after_scan_ = true;
                } else {
                    StartScan(ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN);
                }
                break;
        }
    }
}

void AutoFocus::Move(int32_t position) {
    // A long way takes the lens longer.
    const bool far = std::abs(position - position_) > (range_->maximum - range_->minimum) / 4;
    if (position != position_ && lens_->SetControl(V4L2_CID_FOCUS_ABSOLUTE, position)) {
        position_ = position;
        settle_frames_ = std::max(settle_frames_, far ? kLongSettleFrames : kSettleFrames);
    }
}

void AutoFocus::StartScan(uint8_t state) {
    state_ = state;
    scanning_ = true;
    scan_.clear();
    changed_frames_ = 0;
    reference_wanted_ = false;
    Move(range_->minimum);
}

void AutoFocus::StopScan() {
    scanning_ = false;
    lock_after_scan_ = false;
    scan_.clear();
    changed_frames_ = 0;
    reference_wanted_ = false;
}

void AutoFocus::FinishScan() {
    const auto peak = std::max_element(scan_.begin(), scan_.end());
    const double mean = std::accumulate(scan_.begin(), scan_.end(), 0.0) / scan_.size();
    const bool focused = *peak > mean * kMinPeak;
    double step = 0.0;
    if (focused) {
        step = static_cast<double>(peak - scan_.begin());
        if (peak != scan_.begin() && peak + 1 != scan_.end()) {
            // The top of the parabola through the peak and its neighbours.
            const double before = *(peak - 1);
            const double after = *(peak + 1);
            const double curve = before - 2 * *peak + after;
            if (curve < 0) step += std::clamp((before - after) / (2 * curve), -0.5, 0.5);
        }
    }
    const double span = range_->maximum - range_->minimum;
    Move(range_->minimum + static_cast<int32_t>(std::lround(step * span / (kSteps - 1))));
    LOG(DEBUG) << "AF: " << (focused ? "focused" : "not focused") << " at " << position_
               << ", peak " << *peak << ", mean " << mean;

    const bool lock = lock_after_scan_ || state_ == ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN;
    StopScan();
    reference_wanted_ = true;
    if (lock) {
        state_ = focused ? ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED
                         : ANDROID_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
    } else {
        state_ = focused ? ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED
                         : ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED;
    }
}

void AutoFocus::Update(const IspStats& stats) {
    if (!range_.has_value() || !stats.valid) return;
    if (settle_frames_ > 0) {
        --settle_frames_;
        return;
    }

    if (scanning_) {
        scan_.push_back(stats.sharpness);
        if (static_cast<int>(scan_.size()) == kSteps) {
            FinishScan();
            return;
        }
        const int64_t span = range_->maximum - range_->minimum;
        Move(range_->minimum + static_cast<int32_t>(span * scan_.size() / (kSteps - 1)));
        return;
    }

    if (!continuous()) return;
    if (state_ == ANDROID_CONTROL_AF_STATE_INACTIVE) {
        StartScan(ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN);
        return;
    }
    if (reference_wanted_) {
        reference_wanted_ = false;
        reference_sharpness_ = stats.sharpness;
        reference_luminance_ = stats.green;
        return;
    }
    if (state_ != ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED &&
        state_ != ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED) {
        return;
    }
    const bool changed = Differs(stats.sharpness, reference_sharpness_, kSceneChange) ||
                         Differs(stats.green, reference_luminance_, kSceneChange);
    changed_frames_ = changed ? changed_frames_ + 1 : 0;
    if (changed_frames_ >= kSceneChangeFrames) StartScan(ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN);
}

}  // namespace aidl::android::hardware::camera::mainline

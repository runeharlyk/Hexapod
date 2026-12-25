#pragma once

#include <mapping/distance_field.h>
#include <mapping/occupancy_map.h>
#include <mapping/place_search.h>
#include <mapping/scan.h>
#include <mapping/scan_matcher.h>
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mapping {

enum class Tracking : uint8_t {
    STARTING, // no scan yet
    TRACKING, // the scans fit the map
    LOST,     // they do not: the map is left alone until findPlace() knows the place again
};

/**
 * Draws the map and keeps the robot's place in it. The map's frame is where the robot stood at the first scan. The
 * odometry carries the pose between scans and each scan corrects it; the correction is kept as the place of the
 * odometry's frame in the map, so that the odometry itself is never reset.
 */
class Localizer {
  public:
    // How far off the odometry may be after a step, from the way it went and the angle it turned. Feet that slip make
    // the way come up short; the heading is the gyro's.
    static constexpr float SLIP = 0.3f;        // m per m
    static constexpr float TURN_ERROR = 0.05f; // rad per rad
    // A scan's worth of standing. The heading's must not be less: at a third of it the pose trailed a drift of 1 deg a
    // second, the first scans were drawn aslant, and the map then agreed with itself 2 deg off.
    static constexpr float STILL_M = 0.002f, STILL_RAD = 0.003f;
    // A robot that is carried or pushes against something moves otherwise than its odometry says, scan after scan. What
    // the scans have pulled the pose by, fading by this share a scan, is added to how far off the odometry may be;
    // without it the pose trailed a slow carry by 0.2 m and the map was drawn along with it.
    static constexpr float PULL_KEPT = 0.7f;
    // It counts only in a direction the scan shows at least this well against the clearest one: along a corridor the
    // little that is seen would pull ever harder.
    static constexpr float WELL_SEEN = 0.1f;
    static constexpr float PULLED_M = 0.03f; // from here on the scans are not drawn: the pose is not sure enough
    // A scan is written after so much movement, or time for what moves around a robot that stands.
    static constexpr float WRITE_M = 0.05f, WRITE_RAD = 3 * PI / 180;
    static constexpr int64_t WRITE_US = 500000;
    // Less often once the robot has turned itself on the spot: each scan is drawn a little off and the next is matched
    // against it, so that the place and the map of a robot that looked to and fro crept by 0.2 m. The odometry shows
    // such a turn; it does not show a slow one by hand, whose heading only a map drawn often can follow.
    // The scans in between only fill in what was never seen, a single cell of which closes a goal.
    static constexpr int64_t OWN_TURN_US = 10000000;
    // Below this share of returns that agree with the map a scan is not written, and after LOST_SCANS the place is
    // lost.
    static constexpr float POOR_FIT = 0.5f;
    // So does one of which hardly anything falls on the known map; one with fewer returns than JUDGED tells nothing.
    static constexpr float MIN_KNOWN_SHARE = 0.15f;
    static constexpr int JUDGED = 50;
    static constexpr int LOST_SCANS = 5;
    // A place in doubt is held to more. Set down 1.2 m off in the furnished room, the robot found that 51 % agreed.
    static constexpr float DOUBTED_FIT = 0.8f;
    static constexpr int SURE_SCANS = 5; // in a row that end the doubt

    void restart() {
        _map.clear();
        _pull = {};
        _tracking = Tracking::STARTING;
        _poorScans = 0;
        _doubted = false;
    }

    /**
     * The robot was blind for a while and may have been moved: until its place has proved right again nothing is drawn,
     * and where it does not the place is lost.
     */
    void doubt() {
        if (_tracking != Tracking::TRACKING) return;
        _doubted = true;
        _goodScans = _poorScans = 0;
    }
    bool sure() const { return _tracking == Tracking::TRACKING && !_doubted; }

    /** A new scan: corrects the pose and, where it fits and there is reason to, draws it into the map. */
    void add(const Scan& scan) {
        if (_tracking == Tracking::STARTING) {
            _estimate = {};
            _estimate.covariance = SURE;
            _mapFromOdometry = _estimate.pose * inverse(scan.odometry);
            _lastOdometry = scan.odometry;
            _tracking = Tracking::TRACKING;
            write(scan);
            return;
        }
        const PoseEstimate predicted = predict(scan.odometry);
        _turned += std::fabs((inverse(_lastOdometry) * scan.odometry).yaw);
        _lastOdometry = scan.odometry;
        if (_tracking == Tracking::LOST) {
            _estimate = predicted;
            return;
        }
        const PoseEstimate matched = ScanMatcher::match(_map, scan, predicted);
        _fit = ScanMatcher::fit(_map, scan, matched.pose);
        if (poor(_fit)) {
            _estimate = predicted;
            _goodScans = 0;
            if (++_poorScans >= LOST_SCANS) _tracking = Tracking::LOST;
            return;
        }
        if (_doubted && ++_goodScans >= SURE_SCANS) _doubted = false;
        if (!_doubted) _poorScans = 0;
        const Point pulled = wellSeen(predicted, matched);
        _pull = {PULL_KEPT * _pull.x + pulled.x, PULL_KEPT * _pull.y + pulled.y};
        _estimate = matched;
        _mapFromOdometry = _estimate.pose * inverse(scan.odometry);
        if (_doubted || std::hypot(_pull.x, _pull.y) > PULLED_M) return;
        const Pose moved = inverse(_writtenAt) * _estimate.pose;
        const int64_t since = scan.timeUs - _writtenUs;
        if (std::hypot(moved.x, moved.y) >= WRITE_M || since >= OWN_TURN_US)
            write(scan);
        else if (_turned >= WRITE_RAD)
            _map.fillIn(scan, _estimate.pose);
        else if (std::fabs(moved.yaw) >= WRITE_RAD || since >= WRITE_US)
            write(scan);
    }

    /** Looks for the robot all over the map, from a scan made standing still. Once found it tracks again. */
    PlaceSearch::Result findPlace(const Scan& scan, DistanceField& workspace, void (*rest)() = [] {}) {
        Pose found;
        const PlaceSearch::Result result = _search.find(_map, scan, workspace, found, rest);
        if (result == PlaceSearch::Result::FOUND) {
            _estimate = {found, SURE};
            _mapFromOdometry = found * inverse(scan.odometry);
            _lastOdometry = scan.odometry;
            _tracking = Tracking::TRACKING;
            _pull = {};
            _poorScans = 0;
            _doubted = false;
        }
        return result;
    }

    Tracking tracking() const { return _tracking; }
    /** The robot in the map now, by an odometry newer than the last scan's. */
    Pose pose(const Pose& odometry) const { return _mapFromOdometry * odometry; }
    const PoseEstimate& atLastScan() const { return _estimate; }
    const Fit& fit() const { return _fit; }
    const OccupancyMap& map() const { return _map; }

  private:
    static constexpr Symmetric3 SURE {.xx = 1e-6f, .yy = 1e-6f, .tt = 1e-6f};

    static float square(float value) { return value * value; }

    bool poor(const Fit& fit) const {
        const int returns = fit.known() + fit.onUnseen;
        if (returns < JUDGED) return _doubted;
        return fit.known() < MIN_KNOWN_SHARE * returns || fit.share() < (_doubted ? DOUBTED_FIT : POOR_FIT);
    }

    // How far the scan moved the pose, where it shows it well.
    static Point wellSeen(const PoseEstimate& predicted, const PoseEstimate& matched) {
        const Symmetric3 before = predicted.covariance.inverted(), after = matched.covariance.inverted();
        const ScanMatcher::Sight sight =
            ScanMatcher::sightOf({.xx = after.xx - before.xx, .xy = after.xy - before.xy, .yy = after.yy - before.yy});
        const Point moved {matched.pose.x - predicted.pose.x, matched.pose.y - predicted.pose.y};
        if (sight.least >= WELL_SEEN * sight.most) return moved;
        const float along = moved.x * sight.clearest.x + moved.y * sight.clearest.y;
        return {along * sight.clearest.x, along * sight.clearest.y};
    }

    PoseEstimate predict(const Pose& odometry) const {
        const Pose step = inverse(_lastOdometry) * odometry;
        PoseEstimate out;
        out.pose = _estimate.pose * step;
        // The heading's error turns the step.
        const float dx = out.pose.x - _estimate.pose.x, dy = out.pose.y - _estimate.pose.y;
        const Symmetric3& p = _estimate.covariance;
        const float xt = p.xt - dy * p.tt, yt = p.yt + dx * p.tt;
        const float way = std::hypot(step.x, step.y);
        const float place = square(SLIP * way) + square(STILL_M);
        // Only along the pull: across it nothing says that the odometry is wrong.
        out.covariance = {p.xx - dy * (p.xt + xt) + place + square(_pull.x),
                          p.xy - dy * p.yt + dx * xt + _pull.x * _pull.y,
                          xt,
                          p.yy + dx * (p.yt + yt) + place + square(_pull.y),
                          yt,
                          p.tt + square(TURN_ERROR * step.yaw) + square(STILL_RAD)};
        return out;
    }

    void write(const Scan& scan) {
        _map.write(scan, _estimate.pose);
        _writtenAt = _estimate.pose;
        _turned = 0;
        _writtenUs = scan.timeUs;
    }

    OccupancyMap _map;
    PlaceSearch _search;
    Tracking _tracking = Tracking::STARTING;
    PoseEstimate _estimate; // at the last scan
    Pose _lastOdometry;     // at the last scan
    Pose _mapFromOdometry;
    Point _pull; // in the map's frame
    Fit _fit;
    int _poorScans = 0; // in a row, or since the doubt began
    int _goodScans = 0; // in a row, in doubt
    bool _doubted = false;
    Pose _writtenAt;
    float _turned = 0; // rad to either side since, as the odometry tells
    int64_t _writtenUs = 0;
};

} // namespace mapping

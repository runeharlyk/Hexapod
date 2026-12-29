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
    // How unsure of its place the robot is where no scan shows it, as along a bare corridor, grows by SLIP as well, but
    // by this in the goal moves' gaits, of which the simulated feet lost 3 % at most.
    static constexpr float WALK_SLIP = 0.1f;
    // The feet slide aside as the robot turns on the spot: by up to this, in m per rad, half on a simulated rug.
    static constexpr float TURN_SLIP = 0.05f;
    static constexpr float UNSURE_M = 0.3f; // what the planner keeps from obstacles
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
    // One scan moves the pose by more than this, or PULLED_M, only where it was wrong: walks came to 2 cm and 0.8 deg.
    // So do the last ones together, as a match may take a few scans; what adds up slower the odometry was off by.
    static constexpr float SHIFTED_RAD = 1 * PI / 180;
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
    // Moved 0.5 m along a wall as fast as a hand does it, one that knew its place found 60 %, and drew the room anew
    // there. In walks through the simulated rooms no scan agreed by less than 83 %: as many below as lose a place in
    // doubt put it there.
    static constexpr float DOUBTED_FIT = 0.8f;
    static constexpr int SURE_SCANS = 5; // in a row that end the doubt

    void restart() {
        _map.clear();
        _pull = {};
        _slipped = {};
        _corrected = {};
        _correction = {};
        _tracking = Tracking::STARTING;
        _poorScans = _weakScans = 0;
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

    /**
     * A new scan: corrects the pose and, where it fits and there is reason to, draws it into the map. `slip` is what
     * the odometry may be off by, in m per m, where nothing corrects it.
     */
    void add(const Scan& scan, float slip = SLIP) {
        _shifted = false;
        if (_tracking == Tracking::STARTING) {
            _estimate = {};
            _estimate.covariance = SURE;
            _mapFromOdometry = _estimate.pose * inverse(scan.odometry);
            _lastOdometry = scan.odometry;
            _tracking = Tracking::TRACKING;
            write(scan);
            return;
        }
        PoseEstimate predicted = predict(scan.odometry);
        _turned += std::fabs((inverse(_lastOdometry) * scan.odometry).yaw);
        _lastOdometry = scan.odometry;
        if (_tracking == Tracking::LOST) {
            _estimate = predicted;
            return;
        }
        addSlip(predicted.pose, slip);
        const Pose byOdometry = predicted.pose;
        const ScanMatcher::Slide slide = findAlong(scan, byOdometry);
        if (slide.clear) predicted.pose = {byOdometry.x + slide.by.x, byOdometry.y + slide.by.y, byOdometry.yaw};
        const PoseEstimate matched = ScanMatcher::match(_map, scan, predicted);
        _fit = ScanMatcher::fit(_map, scan, matched.pose);
        if (poor(_fit)) {
            _estimate = {byOdometry, predicted.covariance};
            _goodScans = 0;
            if (++_poorScans >= LOST_SCANS) _tracking = Tracking::LOST;
            return;
        }
        if (_doubted && ++_goodScans >= SURE_SCANS) _doubted = false;
        if (!_doubted) _poorScans = 0;
        const bool weak = _fit.known() >= JUDGED && _fit.share() < DOUBTED_FIT;
        _weakScans = weak && !_doubted ? _weakScans + 1 : 0;
        if (_weakScans >= LOST_SCANS) doubt();
        if (slide.clear) _slipped = {};
        const Point pulled = wellSeen(predicted, matched);
        // The match has corrected this error as far as any other of the odometry's. A larger one it need not have
        // found: only findAlong() ends that.
        if (unsureBy() <= Grid::CELL_M) {
            const std::array<float, 3> left =
                matched.covariance * (predicted.covariance.inverted() * std::array {_slipped.x, _slipped.y, 0.0f});
            const Point clearest = sightAdded(predicted, matched).clearest, along {-clearest.y, clearest.x};
            const bool held = ScanMatcher::holds(_map, scan, matched.pose, along);
            const float kept = held ? 0 : along.x * (_slipped.x - left[0]) + along.y * (_slipped.y - left[1]);
            _slipped = {left[0] + kept * along.x, left[1] + kept * along.y};
        }
        _pull = {PULL_KEPT * _pull.x + pulled.x, PULL_KEPT * _pull.y + pulled.y};
        _shifted = correctedTooFar(byOdometry, matched.pose);
        addCorrection(byOdometry, matched.pose);
        _estimate = matched;
        _mapFromOdometry = _estimate.pose * inverse(scan.odometry);
        if (_doubted || slide.elsewhere || std::hypot(_pull.x, _pull.y) > PULLED_M) return;
        const Pose moved = inverse(_writtenAt) * _estimate.pose;
        const int64_t since = scan.timeUs - _writtenUs;
        if (std::hypot(moved.x, moved.y) >= WRITE_M || since >= OWN_TURN_US)
            write(scan);
        else if (_turned >= WRITE_RAD)
            _map.fillIn(scan, _estimate.pose, misleading(scan));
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
            _slipped = {};
            _corrected = {};
            _poorScans = 0;
            _doubted = false;
            _shifted = true;
        }
        return result;
    }

    Tracking tracking() const { return _tracking; }
    /** The robot in the map now, by an odometry newer than the last scan's. */
    Pose pose(const Pose& odometry) const { return _mapFromOdometry * odometry; }
    const PoseEstimate& atLastScan() const { return _estimate; }
    /** How far off the pose may be, in m, along the one direction in which the scans do not show it. */
    float unsureBy() const { return std::hypot(_slipped.x, _slipped.y); }
    /** Whether that is too much to walk by. */
    bool unsure() const { return unsureBy() > UNSURE_M; }
    /** Whether the last scans put the robot elsewhere than the ones before them: they were taken from a wrong place. */
    bool shifted() const { return _shifted; }
    /** By how much the scans have moved the pose in all, in m on the map, but for what feet that slip explain. */
    const Point& correction() const { return _correction; }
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

    static ScanMatcher::Sight sightAdded(const PoseEstimate& predicted, const PoseEstimate& matched) {
        const Symmetric3 before = predicted.covariance.inverted(), after = matched.covariance.inverted();
        return ScanMatcher::sightOf(
            {.xx = after.xx - before.xx, .xy = after.xy - before.xy, .yy = after.yy - before.yy});
    }

    // How far the scan moved the pose, where it shows it well.
    static Point wellSeen(const PoseEstimate& predicted, const PoseEstimate& matched) {
        const ScanMatcher::Sight sight = sightAdded(predicted, matched);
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

    // Always away from where the pose stands: how the errors of two ways add up is not known.
    void addSlip(const Pose& to, float share) {
        const Point step {to.x - _estimate.pose.x, to.y - _estimate.pose.y};
        if (step.x * _slipped.x + step.y * _slipped.y < 0) share = -share;
        _slipped = {_slipped.x + share * step.x, _slipped.y + share * step.y};
    }

    // Whether the scan moves the pose from `from`, where the odometry has it, by more than that may be off, or the last
    // ones did together. Feet that push against something fall short of their step, by as much as all of it: the pose
    // was right before and is right again.
    bool correctedTooFar(const Pose& from, const Pose& to) {
        const Pose by {to.x - from.x, to.y - from.y, wrapAngle(to.yaw - from.yaw)};
        const Point ahead {from.x - _estimate.pose.x, from.y - _estimate.pose.y};
        const float way = std::hypot(ahead.x, ahead.y);
        const float back = way == 0 ? 0 : -(by.x * ahead.x + by.y * ahead.y) / (way * way);
        const float held = std::clamp(back, 0.0f, 1.0f);
        _corrected = {PULL_KEPT * _corrected.x + by.x + held * ahead.x,
                      PULL_KEPT * _corrected.y + by.y + held * ahead.y, PULL_KEPT * _corrected.yaw + by.yaw};
        const float off = std::hypot(_corrected.x, _corrected.y);
        if (off <= PULLED_M && std::fabs(_corrected.yaw) <= SHIFTED_RAD) return false;
        _corrected = {};
        return true;
    }

    // Feet that push against something fall short by more than they are allowed here, and look the same as a place that
    // was too far ahead and is put right.
    void addCorrection(const Pose& from, const Pose& to) {
        const Point by {to.x - from.x, to.y - from.y};
        const float size = std::hypot(by.x, by.y);
        const float byFeet = WALK_SLIP * distance(Point {from.x, from.y}, Point {_estimate.pose.x, _estimate.pose.y}) +
                             TURN_SLIP * std::fabs(wrapAngle(from.yaw - _estimate.pose.yaw));
        if (size <= byFeet) return;
        const float left = 1 - byFeet / size;
        _correction = {_correction.x + left * by.x, _correction.y + left * by.y};
    }

    // Looks along the unsure direction for where the scan fits.
    ScanMatcher::Slide findAlong(const Scan& scan, const Pose& pose) const {
        const float off = unsureBy();
        if (off <= Grid::CELL_M) return {};
        const float reach = 1 + 2 * Grid::CELL_M / off;
        return ScanMatcher::slide(_map, scan, pose, {reach * _slipped.x, reach * _slipped.y});
    }

    /**
     * Picks what is not to be drawn: across the unsure direction all that findAlong() does not judge, or a wall seen
     * from afar would stand at the wrong place before the robot is near enough to know it again.
     */
    struct Misleading {
        const Scan& scan;
        bool unsure;
        Point along; // the unsure direction, in the scan's frame

        bool operator()(const ScanPoint& p) const {
            const bool surfaceKnown = p.across.x != 0 || p.across.y != 0;
            return unsure && (!surfaceKnown || ScanMatcher::across(p, along)) &&
                   !ScanMatcher::surelyAboveFloor(scan, p);
        }
    };
    Misleading misleading(const Scan& scan) const {
        const float off = unsureBy();
        if (off <= Grid::CELL_M) return {scan, false, {}};
        return {scan, true, ScanMatcher::inScan(_estimate.pose, {_slipped.x / off, _slipped.y / off})};
    }

    void write(const Scan& scan) {
        // From a wrong place it would take away the very walls by which it could know it again.
        _map.write(scan, _estimate.pose, misleading(scan), !unsure());
        _map.noteWalls(scan, _estimate.pose, ScanMatcher::Walls(scan));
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
    Point _pull;       // in the map's frame
    Point _slipped;    // that the odometry may be off by and no scan has shown, in the map's frame
    Pose _corrected;   // by the last scans together, in the map's frame
    Point _correction; // in the map's frame, never fading
    bool _shifted = false;
    Fit _fit;
    int _poorScans = 0; // in a row, or since the doubt began
    int _goodScans = 0; // in a row, in doubt
    int _weakScans = 0; // in a row, that would not do in doubt
    bool _doubted = false;
    Pose _writtenAt;
    float _turned = 0; // rad to either side since, as the odometry tells
    int64_t _writtenUs = 0;
};

} // namespace mapping

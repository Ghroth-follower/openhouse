#include "sensor_diagnostics.hpp"

#include <algorithm>
#include <cmath>

#include "lh/angles.hpp"

namespace lh {

const char* ToString(SensorVerdict v) {
  switch (v) {
    case SensorVerdict::Good: return "good";
    case SensorVerdict::Covered: return "covered";
    case SensorVerdict::Weak: return "weak";
    case SensorVerdict::Dead: return "dead";
    case SensorVerdict::Reflection: return "reflection";
    case SensorVerdict::Inaccurate: return "inaccurate";
    default: return "untested";
  }
}

namespace runtime {
namespace {
// The middle value of the positive ones, -1 for none.
double Median(std::vector<double> v) {
  if (v.empty()) return -1;
  const auto mid = v.begin() + long(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}
}  // namespace

SensorDiagnostics::SensorDiagnostics(const TrackedObjectModel& model) {
  for (const auto& [channel, index] : model.channelToIndex) {
    if (channel < 0 || channel >= 32 || index < 0 || size_t(index) >= model.points.size() || size_t(index) >= model.normals.size()) continue;
    indexOf_[channel] = channels_.size();
    channels_.push_back(channel);
    points_.emplace_back(model.points[size_t(index)].data());
    normals_.push_back(Eigen::Vector3d(model.normals[size_t(index)].data()).normalized());
  }
  sensors_.resize(channels_.size());
}

void SensorDiagnostics::Tally::Add(const Tally& o) {
  light.expected += o.light.expected; light.expectedHit += o.light.expectedHit; light.hits += o.light.hits;
  light.used += o.light.used; light.outliers += o.light.outliers; light.grazing += o.light.grazing;
  light.refused += o.light.refused; light.behind += o.light.behind;
  errorSq += o.errorSq; errors += o.errors; widthSum += o.widthSum; widths += o.widths;
}

SensorLight SensorDiagnostics::Tally::Summary() const {
  SensorLight out = light;
  out.error = errors ? std::sqrt(errorSq / errors) : -1;
  out.width = widths ? widthSum / widths : -1;
  return out;
}

// Equal-area cells: 8 bands of height, 8 sectors around.
int SensorDiagnostics::DirectionCell(const Eigen::Vector3d& d) {
  const int band = std::clamp(int((d.y() + 1) * 4), 0, 7);
  const int sector = std::clamp(int((std::atan2(d.z(), d.x()) / kTwoPi + 0.5) * 8), 0, 7);
  return band * 8 + sector;
}

// Whether a sweep plane of the base station reaches a point in its frame (it looks along -z). 2.0: each plane is
// tilted 30 degrees and sweeps +-75 degrees; a few degrees are left off, where the edge isn't sharp.
bool SensorDiagnostics::InView(const Eigen::Vector3d& p, bool lh2, int plane) {
  const double r = std::hypot(p.x(), p.z());
  if (r < 1e-6 || p.norm() > kExpectedRange) return false;
  constexpr double kDeg = kRadiansPerDegree;
  if (!lh2) return p.z() < 0 && std::abs(std::atan2(p.x(), -p.z())) < 55 * kDeg && std::abs(std::atan2(p.y(), -p.z())) < 55 * kDeg;
  if (std::abs(std::atan2(p.y(), r)) > 50 * kDeg) return false;
  const double s = std::tan((plane ? 30 : -30) * kDeg) * p.y() / r;
  return std::abs(s) <= 1 && std::abs(std::atan2(-p.z(), p.x()) - std::asin(s) - 90 * kDeg) < 70 * kDeg;
}

void SensorDiagnostics::OnFrame(const OpticalFrame& frame, const FrameOutcome& outcome,
                                const std::optional<Eigen::Isometry3d>& baseFromImu, double turnRate, bool lh2) {
  if (!frame.baseSerial || channels_.empty()) return;
  double time = frame.syncTime;
  if (!frame.samples.empty()) time = frame.samples.front().time;
  // A new clock (the radio reconnected): "now" starts over, the totals stay.
  if (time < last_ - 2 || time > last_ + 30) buckets_.clear();
  else if (time > last_) seconds_ += std::min(time - last_, 0.1);
  last_ = buckets_.empty() ? time : std::max(last_, time);
  turnRate_ = turnRate;
  if (baseFromImu) posedAt_ = last_;

  BaseState& base = bases_[frame.baseSerial];
  if (base.links.empty()) base.links.resize(channels_.size());
  base.lh2 = lh2;
  if (buckets_.empty() || last_ - buckets_.back().start >= kBucket) buckets_.push_back({last_, {}});
  while (buckets_.size() > size_t(kRecent / kBucket) + 1) buckets_.pop_front();
  Bucket::Entry& recent = buckets_.back().bases[frame.baseSerial];
  if (recent.sensors.empty()) recent.sensors.resize(channels_.size());

  std::vector<Tally> tally(channels_.size());
  int lit = 0;
  for (const auto& s : frame.samples) {
    const auto at = indexOf_.find(s.sensor);
    if (at == indexOf_.end()) continue;
    Tally& t = tally[at->second];
    if (!t.light.hits) ++lit;
    ++t.light.hits;
    if (!lh2 && s.width > 0) { t.widthSum += s.width; ++t.widths; }
    base.links[at->second].lastHit = last_;
  }
  if (lit) { ++recent.frames; recent.hits += uint32_t(lit); }
  for (const auto& s : outcome.samples) {
    const auto at = indexOf_.find(s.sensor);
    if (at == indexOf_.end()) continue;
    Tally& t = tally[at->second];
    switch (s.fate) {
      case FrameOutcome::Fate::Used: ++t.light.used; break;
      case FrameOutcome::Fate::Outlier: ++t.light.outliers; break;
      case FrameOutcome::Fate::Grazing: ++t.light.grazing; break;
      case FrameOutcome::Fate::Refused: ++t.light.refused; break;
    }
    // A refused sweep's error is the pose's or the base station's, not the sensor's.
    if (std::isfinite(s.error) && (s.fate == FrameOutcome::Fate::Used || s.fate == FrameOutcome::Fate::Outlier)) {
      t.errorSq += s.error * s.error;
      ++t.errors;
    }
  }

  base.placed = baseFromImu.has_value();
  const int plane = frame.axis & 1;
  if (baseFromImu) {
    const Eigen::Isometry3d imuFromBase = baseFromImu->inverse();
    base.position = imuFromBase.translation();
    const bool slow = turnRate < kSlowTurn;
    for (size_t i = 0; i < channels_.size(); ++i) {
      LinkState& link = base.links[i];
      link.direction = (base.position - points_[i]).normalized();
      const double cos = std::clamp(normals_[i].dot(link.direction), -1.0, 1.0);
      link.incidence = std::acos(cos);
      link.at = last_;
      const Eigen::Vector3d inBase = *baseFromImu * points_[i];
      const bool facing = cos > kExpectedCos, inView = facing && InView(inBase, lh2, plane);
      link.facing = inView || (facing && InView(inBase, lh2, 1 - plane));
      if (!slow) continue;
      const bool hit = tally[i].light.hits > 0;
      if (hit && cos < kBehindCos) tally[i].light.behind += tally[i].light.hits;
      if (!inView || lit - int(hit) < kNeighboursLit) continue;
      ++tally[i].light.expected;
      tally[i].light.expectedHit += hit;
      auto& cell = sensors_[i].directions[size_t(DirectionCell(link.direction))];
      ++cell.expected;
      cell.hit += hit;
    }
  }
  for (size_t i = 0; i < channels_.size(); ++i) {
    base.links[i].planes[size_t(plane)].Add(tally[i]);
    recent.sensors[i].Add(tally[i]);
  }
}

SensorReport SensorDiagnostics::Report(double now, const Eigen::Isometry3d& imuFromHead) const {
  SensorReport out;
  const Eigen::Isometry3d headFromImu = imuFromHead.inverse();
  const auto vec = [](const Eigen::Vector3d& v) { return std::array<double, 3>{v.x(), v.y(), v.z()}; };
  out.seconds = seconds_;
  now = std::max(now, last_);
  // The device stopped sending light altogether: nothing is lit "now".
  const bool live = now - last_ < kRecent;
  out.tracking = live && last_ - posedAt_ < kRecent;
  out.still = turnRate_ < 0.15;
  // The recent buckets cover up to kRecent + kBucket.
  const double span = buckets_.empty() ? kRecent : std::clamp(last_ - buckets_.front().start, kBucket, kRecent + kBucket);

  std::vector<Tally> totals(channels_.size());
  out.sensors.resize(channels_.size());
  for (size_t i = 0; i < channels_.size(); ++i) {
    auto& s = out.sensors[i];
    s.channel = channels_[i];
    s.position = vec(headFromImu * points_[i]);
    s.normal = vec(headFromImu.rotation() * normals_[i]);
    for (const auto& cell : sensors_[i].directions) s.directions += cell.expected > 0;
  }
  for (const auto& [id, base] : bases_) {
    SensorReport::Base b;
    b.id = id;
    b.lh2 = base.lh2;
    b.placed = base.placed && out.tracking;
    if (b.placed) {
      const Eigen::Vector3d p = headFromImu * base.position;
      b.distance = p.norm();
      if (b.distance > 1e-6) b.direction = vec(p / b.distance);
    }
    uint32_t frames = 0, hits = 0;
    std::vector<Tally> recent(channels_.size());
    if (live)
      for (const auto& bucket : buckets_)
        if (const auto e = bucket.bases.find(id); e != bucket.bases.end()) {
          frames += e->second.frames;
          hits += e->second.hits;
          for (size_t i = 0; i < recent.size(); ++i) recent[i].Add(e->second.sensors[i]);
        }
    b.sweepsPerSecond = frames / span;
    b.sensorsPerSweep = frames ? double(hits) / frames : 0;
    Tally all;
    const int index = int(out.bases.size());
    for (size_t i = 0; i < channels_.size(); ++i) {
      const LinkState& state = base.links[i];
      SensorReport::Link link;
      link.base = index;
      link.lit = live && now - state.lastHit < kRecent;
      link.hitsPerSecond = recent[i].light.hits / span;
      link.recent = recent[i].Summary();
      if (b.placed && now - state.at < kRecent) {
        link.facing = state.facing;
        link.incidence = state.incidence;
        link.direction = vec(headFromImu.rotation() * state.direction);
      }
      for (size_t plane = 0; plane < 2; ++plane) {
        link.planes[plane] = state.planes[plane].Summary();
        totals[i].Add(state.planes[plane]);
        all.Add(state.planes[plane]);
      }
      out.sensors[i].litBy += link.lit;
      out.sensors[i].links.push_back(link);
    }
    b.total = all.Summary();
    out.bases.push_back(b);
  }
  for (size_t i = 0; i < channels_.size(); ++i) out.sensors[i].total = totals[i].Summary();
  Judge(&out);
  return out;
}

void SensorDiagnostics::Judge(SensorReport* report) const {
  std::vector<double> rates, errors;
  for (const auto& s : report->sensors) {
    if (s.total.expected >= kGoodHits && s.total.Rate() > kDeadRate) rates.push_back(s.total.Rate());
    if (s.total.used >= kGoodHits && s.total.error >= 0) errors.push_back(s.total.error);
  }
  report->typicalRate = Median(rates);
  report->typicalError = Median(errors);
  for (size_t i = 0; i < report->sensors.size(); ++i) {
    auto& s = report->sensors[i];
    const SensorLight& t = s.total;
    for (const auto& cell : sensors_[i].directions)
      s.clearDirections += report->typicalRate > 0 && cell.expected >= kDirectionSweeps &&
                           cell.hit >= kClearShare * report->typicalRate * cell.expected;
    const double enough = std::min(double(t.expected) / kEnoughSweeps, double(s.directions) / kEnoughDirections);
    const bool tested = t.expected >= kEnoughSweeps && s.directions >= kEnoughDirections;
    const double weak = kWeakShare * report->typicalRate;
    if (t.behind >= kBehindHits && t.behind > kBehindShare * t.hits) s.verdict = SensorVerdict::Reflection;
    else if (t.used + t.outliers >= kGoodHits &&
             (t.outliers > kOutlierShare * (t.used + t.outliers) ||
              (report->typicalError > 0 && t.error > std::max(kErrorFloor, kErrorFactor * report->typicalError))))
      s.verdict = SensorVerdict::Inaccurate;
    else if (t.expected >= kGoodHits && t.Rate() >= weak && t.Rate() > kDeadRate) s.verdict = SensorVerdict::Good;
    // Plenty of fitting hits, though hardly any where it was sure to see them (its normal is a little off, say)
    else if (t.expected < kGoodHits && t.used >= kEnoughSweeps) s.verdict = SensorVerdict::Good;
    else if (tested)
      s.verdict = t.Rate() < kDeadRate ? SensorVerdict::Dead : s.clearDirections >= kClearDirections ? SensorVerdict::Covered : SensorVerdict::Weak;
    else s.verdict = SensorVerdict::Untested;
    s.progress = s.verdict == SensorVerdict::Untested ? std::clamp(enough, 0.0, 0.99) : 1.0;
  }
}

}  // namespace runtime
}  // namespace lh

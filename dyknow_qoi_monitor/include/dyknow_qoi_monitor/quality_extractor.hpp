#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace dyknow
{

// ── Abstract base class for per-topic quality extractors ──────────────────────
template<typename MsgT>
class QualityExtractor
{
public:
  virtual ~QualityExtractor() = default;

  // Return a quality score in [0, 1] or NaN if not computable.
  virtual double extract_accuracy(const MsgT & msg) = 0;

  // Measurement noise (stddev) for the Kalman R matrix.
  // Default: 0.1 (10% uncertainty).
  virtual double accuracy_stddev(const MsgT & /*msg*/) {return 0.1;}

  const std::string & topic() const {return topic_;}
  void set_topic(const std::string & t) {topic_ = t;}

private:
  std::string topic_;
};

// ── Passthrough extractor (For messages that actually have a .data field) ─────
template<typename MsgT>
class PassthroughExtractor : public QualityExtractor<MsgT>
{
public:
  double extract_accuracy(const MsgT & msg) override
  {
    return std::clamp(static_cast<double>(msg.data), 0.0, 1.0);
  }

  double accuracy_stddev(const MsgT & /*msg*/) override
  {
    return 0.001;
  }
};

// ── Tier 0 Extractor (For messages like Header where we only track latency) ───
template<typename MsgT>
class Tier0Extractor : public QualityExtractor<MsgT>
{
public:
  double extract_accuracy(const MsgT & /*msg*/) override
  {
    // Return NaN so the Kalman Filter ignores accuracy and only tracks latency/throughput
    return std::numeric_limits<double>::quiet_NaN();
  }

  double accuracy_stddev(const MsgT & /*msg*/) override
  {
    return 0.001;
  }
};

// ── NormalStochasticMsg extractor ─────────────────────────────────────────────
template<typename NormalStochasticMsgT>
class NormalStochasticExtractor : public QualityExtractor<NormalStochasticMsgT>
{
public:
  double extract_accuracy(const NormalStochasticMsgT & msg) override
  {
    return std::clamp(static_cast<double>(msg.mean), 0.0, 1.0);
  }

  double accuracy_stddev(const NormalStochasticMsgT & msg) override
  {
    // Updated to use .stddev instead of .sd to match your standard message!
    return std::max(0.001, static_cast<double>(msg.stddev));
  }
};

}  // namespace dyknow

/***********************************************************************//**
 * @file		SIL_multi_pass.h
 * @brief		multi-pass software-in-the-loop: non-causal wind, vario and
 * 			energy compensation (analyzer only)
 * @license 		This project is released under the GNU Public License GPL-3.0
 *
 * The analyzer runs the algorithms SIL_PASSES times over the same log file.
 * Every pass starts from the same state with the same EEPROM data.
 * Each pass records the causal wind, vario and energy compensation per output
 * sample (100 Hz). Between the passes non-causal versions are derived from
 * them, which the next pass can read at any sample offset:
 *
 *   SIL::multi_pass_t &mp = SIL::multi_pass_t::instance();
 *   float3vector wind;
 *   if( mp.previous( SIL::NONCAUSAL_WIND_NORTH, 0, wind))  // false in the first pass
 *     ...
 *
 * The non-causal wind reaches the speed compensator through the INJECT_EXTERNAL_WIND
 * hook in navigator.cpp, no further lib changes. The EEPROM data are the same in every pass.
 **************************************************************************/

#ifndef SRC_SIL_MULTI_PASS_H_
#define SRC_SIL_MULTI_PASS_H_

#include <vector>
#include <stdint.h>
#include <cmath>
#include "float3vector.h"
#include "pt2.h"

namespace SIL
{

//! one value per output sample
enum channel_t
{
  // causal, recorded by the analyzer in every pass
  WIND_NORTH, WIND_EAST, WIND_DOWN,	//!< unprocessed instant wind: GNSS velocity - TAS * heading, NED, airborne only
  VARIO_UNCOMPENSATED,			//!< GNSS vertical speed, positive = climbing
  SPEED_COMPENSATION,			//!< energy compensation of the GNSS vario
  VARIO_TEK,				//!< VARIO_UNCOMPENSATED + SPEED_COMPENSATION, before the vario filter
  VARIO_UDU_TEK,			//!< KalmanVario_UDU uncompensated + SPEED_COMPENSATION, before the vario filter, where valid

  // non-causal, derived between the passes from the pass just finished
  NONCAUSAL_WIND_NORTH, NONCAUSAL_WIND_EAST, NONCAUSAL_WIND_DOWN,
  NONCAUSAL_VARIO_UNCOMPENSATED,
  NONCAUSAL_SPEED_COMPENSATION,
  NONCAUSAL_VARIO_TEK,
  NONCAUSAL_VARIO_UDU,

  CHANNELS
};

class multi_pass_t
{
public:
  static multi_pass_t & instance( void)
  {
    static multi_pass_t the_instance;
    return the_instance;
  }

  unsigned pass( void) const   { return pass_number; }	//!< 0 = first pass
  unsigned sample( void) const { return sample_index; }	//!< current output sample, 100 Hz, from the file start

  //! analyzer: begin a pass, the data of the previous pass stay readable via previous()
  void begin_pass( unsigned pass)
  {
    pass_number = pass;
    sample_index = 0;
    for( unsigned ch = 0; ch < CHANNELS; ++ch)
      {
	current_value[ch].clear();
	current_valid[ch].clear();
      }
  }

  //! analyzer: the following record() / previous() calls refer to this sample
  void set_sample( unsigned sample)
  {
    sample_index = sample;
  }

  //! analyzer: the values recorded in this pass become the previous pass's values
  void end_pass( void)
  {
    for( unsigned ch = 0; ch < CHANNELS; ++ch)
      {
	previous_value[ch].swap( current_value[ch]);
	previous_valid[ch].swap( current_valid[ch]);
	current_value[ch].clear();
	current_valid[ch].clear();
      }
  }

  //! record a value of the current pass at the current sample
  void record( channel_t ch, float value)
  {
    std::vector<float>   &v  = current_value[ch];
    std::vector<uint8_t> &ok = current_valid[ch];
    if( v.size() <= sample_index)
      {
	v.resize( sample_index + 1, 0.0f);
	ok.resize( sample_index + 1, 0);
      }
    v[sample_index]  = value;
    ok[sample_index] = 1;
  }

  void record( channel_t first_of_three, const float3vector &value)
  {
    for( unsigned i = 0; i < 3; ++i)
      record( (channel_t)( first_of_three + i), value[i]);
  }

  //! value of the previous pass at current sample + offset (samples, positive = future)
  //! @return false in the first pass, outside of the recorded range or where nothing was recorded
  bool previous( channel_t ch, int offset, float &value) const
  {
    int64_t i = (int64_t)sample_index + offset;
    const std::vector<uint8_t> &ok = previous_valid[ch];
    if( i < 0 || i >= (int64_t)ok.size() || not ok[i])
      return false;
    value = previous_value[ch][i];
    return true;
  }

  bool previous( channel_t first_of_three, int offset, float3vector &value) const
  {
    float3vector v;
    for( unsigned i = 0; i < 3; ++i)
      if( not previous( (channel_t)( first_of_three + i), offset, v[i]))
	return false;
    value = v;
    return true;
  }

  //! between passes: dst = mean of src over [t - half_window, t + half_window], valid samples only
  void derive_centered_mean( channel_t src, channel_t dst, unsigned half_window)
  {
    const std::vector<float>   &v  = previous_value[src];
    const std::vector<uint8_t> &ok = previous_valid[src];
    const size_t n = v.size();
    std::vector<double>   sum( n + 1, 0.0);
    std::vector<uint32_t> count( n + 1, 0);
    for( size_t i = 0; i < n; ++i)
      {
	sum[i + 1]   = sum[i]   + ( ok[i] ? v[i] : 0.0);
	count[i + 1] = count[i] + ( ok[i] ? 1 : 0);
      }
    std::vector<float>   &out    = previous_value[dst];
    std::vector<uint8_t> &out_ok = previous_valid[dst];
    out.assign( n, 0.0f);
    out_ok.assign( n, 0);
    for( size_t i = 0; i < n; ++i)
      {
	size_t lo = i > half_window ? i - half_window : 0;
	size_t hi = i + half_window + 1 < n ? i + half_window + 1 : n;
	uint32_t c = count[hi] - count[lo];
	if( c == 0)
	  continue;
	out[i]    = (float)( ( sum[hi] - sum[lo]) / c);
	out_ok[i] = 1;
      }
  }

  //! between passes: dst = Gaussian-weighted mean of src, sigma in samples, truncated at +- 4 sigma.
  //! Normalized over the valid samples: gaps and the ends of the data are bridged by the
  //! valid neighbors, dst is valid wherever valid data are within the window.
  //! Computed on block sums of `decimation` samples, interpolated linearly back to the sample rate
  //! (adds a box of decimation samples, negligible for sigma >> decimation).
  void derive_gaussian( channel_t src, channel_t dst, double sigma_samples, unsigned decimation = 10)
  {
    const std::vector<float>   &v  = previous_value[src];
    const std::vector<uint8_t> &ok = previous_valid[src];
    const size_t n = v.size();
    std::vector<float>   &out    = previous_value[dst];
    std::vector<uint8_t> &out_ok = previous_valid[dst];
    out.assign( n, 0.0f);
    out_ok.assign( n, 0);
    if( n == 0 || decimation == 0 || not ( sigma_samples > 0.0))
      return;

    const long blocks = (long)( ( n + decimation - 1) / decimation);
    std::vector<double> block_sum( blocks, 0.0), block_count( blocks, 0.0);
    for( size_t i = 0; i < n; ++i)
      if( ok[i])
	{
	  block_sum[i / decimation]   += v[i];
	  block_count[i / decimation] += 1.0;
	}

    const double sigma = sigma_samples / decimation; // in blocks
    const long half = (long)std::ceil( 4.0 * sigma);
    std::vector<double> weight( 2 * half + 1);
    for( long k = -half; k <= half; ++k)
      weight[k + half] = std::exp( -0.5 * ( k / sigma) * ( k / sigma));

    std::vector<double>  block_out( blocks, 0.0);
    std::vector<uint8_t> block_ok( blocks, 0);
    for( long b = 0; b < blocks; ++b)
      {
	const long lo = b - half > 0 ? b - half : 0;
	const long hi = b + half < blocks - 1 ? b + half : blocks - 1;
	double numerator = 0.0, denominator = 0.0;
	for( long c = lo; c <= hi; ++c)
	  {
	    numerator   += weight[c - b + half] * block_sum[c];
	    denominator += weight[c - b + half] * block_count[c];
	  }
	if( denominator > 0.0)
	  {
	    block_out[b] = numerator / denominator;
	    block_ok[b] = 1;
	  }
      }

    // linear interpolation between the block centers
    const double center_offset = 0.5 * ( decimation - 1);
    for( size_t i = 0; i < n; ++i)
      {
	double position = ( i - center_offset) / decimation;
	if( position < 0.0)
	  position = 0.0;
	long b0 = (long)position;
	if( b0 > blocks - 1)
	  b0 = blocks - 1;
	const long b1 = b0 + 1 < blocks ? b0 + 1 : b0;
	const double fraction = b1 == b0 ? 0.0 : position - b0;
	if( block_ok[b0] && block_ok[b1])
	  out[i] = (float)( block_out[b0] + fraction * ( block_out[b1] - block_out[b0]));
	else if( block_ok[b0])
	  out[i] = (float)block_out[b0];
	else if( block_ok[b1])
	  out[i] = (float)block_out[b1];
	else
	  continue;
	out_ok[i] = 1;
      }
  }

  //! between passes: dst = src filtered by pt2 forward and backward in time (zero phase, no delay),
  //! f_cutoff_by_f_sampling as for pt2; gaps are bridged by holding the last valid value
  void derive_zero_phase_pt2( channel_t src, channel_t dst, float f_cutoff_by_f_sampling)
  {
    const std::vector<float>   &v  = previous_value[src];
    const std::vector<uint8_t> &ok = previous_valid[src];
    const size_t n = v.size();
    std::vector<float>   &out    = previous_value[dst];
    std::vector<uint8_t> &out_ok = previous_valid[dst];
    out.assign( n, 0.0f);
    out_ok.assign( ok.begin(), ok.end());

    size_t first = 0;
    while( first < n && not ok[first])
      ++first;
    if( first == n)
      return;

    pt2<double,double> filter( f_cutoff_by_f_sampling); // double: poles very close to 1
    double input = v[first];
    std::vector<double> forward( n - first);
    filter.settle( input);
    for( size_t i = first; i < n; ++i)
      {
	if( ok[i])
	  input = v[i];
	forward[i - first] = filter.respond( input);
      }
    filter.settle( forward[n - 1 - first]);
    for( size_t i = n; i-- > first; )
      out[i] = (float)filter.respond( forward[i - first]);
  }

private:
  multi_pass_t( void)
  : pass_number( 0),
    sample_index( 0)
  {}

  unsigned pass_number;
  unsigned sample_index;
  std::vector<float>   current_value[CHANNELS], previous_value[CHANNELS];
  std::vector<uint8_t> current_valid[CHANNELS], previous_valid[CHANNELS];
};

} // namespace SIL

#endif /* SRC_SIL_MULTI_PASS_H_ */

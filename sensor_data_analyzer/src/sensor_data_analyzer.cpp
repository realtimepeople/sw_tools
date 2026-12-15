/***********************************************************************//**
 * @file		sensor_data_analyzer.cpp
 * @brief		PC-based Software-In-The-Loop Data Analyzer
 * @author		Dr. Klaus Schaefer
 * @copyright 		Copyright 2021 Dr. Klaus Schaefer. All rights reserved.
 * @license 		This project is released under the GNU Public License GPL-3.0

    <Larus Flight Sensor Firmware>

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.

 **************************************************************************/

#ifdef _WIN32
# include "windows.h"
#else
# include <unistd.h>
#endif

#include <system_configuration.h>

#include <iostream>
#include <fstream>
#include "stdio.h"
#include "stdlib.h"
#include "string.h"
#include "time.h"
#include "math.h"
#include "persistent_data_file_emulation.h"
#include "data_structures.h"
#include "persistent_data.h"
#include "EEPROM_emulation.h"
#include "organizer.h"
#include <fenv.h>
#include "system_state.h"
#include "magnetic_induction_report.h"
#include "ascii_support.h"
#include "abstract_EEPROM_storage.h"
#include "flexible_log_file_implementation.h"
#include "persistent_data.h"
#include "compass_calibrator_3D.h"
#include "mutex_implementation.h"
#include "takeoff_finder.h"
#include "SIL_multi_pass.h"
#include <new>
#if EXPORT_PARQUET_FILE
# include "parquet_export.h"
# include "utc_time_of_week.h"
# include <string>
#endif

void print_flight_event_info( uint32_t data, unsigned time);

#define MAX_SUPPORTED_RECORD_SIZE_WORDS 256
#define PRINT_GNSS_RATE 0
#define HONORIZE_EXTERNAL_INDUCTION 1
uint32_t buffer[128];
flexible_log_file_implementation_t flex_file (buffer, 128);

#if INJECT_EXTERNAL_WIND
float3vector external_wind;
#endif

bool
write_block (uint32_t *p_data, uint32_t size_words)
{
  return flex_file.write_block (p_data, size_words);
}

void
signal_logger_event (uint32_t event)
{

}

Mutex_Wrapper_Type my_mutex;

magnetic_calculation_data_t temporary_mag_calculation_data;

compass_calibrator_3D_t compass_calibrator_3D (temporary_mag_calculation_data);
compass_calibrator_3D_t external_compass_calibrator_3D (
    temporary_mag_calculation_data);

void
trigger_compass_calibrator_3D_calculation (bool calculate_external_magnetometer)
{
  if (calculate_external_magnetometer)
    external_compass_calibrator_3D.calculate ();
  else
    compass_calibrator_3D.calculate ();
}

#ifdef _WIN32
# pragma float_control(except, on)
#endif

using namespace std;

uint32_t system_state;
state_vector_t state_vector;
D_GNSS_coordinates_t coordinates;
measurement_data_t observations;
supplementary_data_t supplementary_data;

uint32_t fake_system_state // fake system state here in lack of hardware
= GNSS_AVAILABLE | MTI_SENSOR_AVAILABE | MS5611_STATIC_AVAILABLE
    | PITOT_SENSOR_AVAILABLE;

uint32_t UNIQUE_ID[4] =
  { 0x4711, 0, 0, 0 };

//! bring a global object back to its state at program start: zero, then default-constructed
template<class T>
  void
  reset_global (T &object)
  {
    object.~T ();
    memset ((void*) &object, 0, sizeof(T));
    new (&object) T;
  }

int
main (int argc, char *argv[])
{
  organizer_t *organizer=0;

#ifndef _WIN32
  // avoid using FE_UNDERFLOW as it may occur occasionally when filters decay
  feenableexcept ( FE_DIVBYZERO | FE_INVALID | FE_OVERFLOW);
#endif

  if ((argc != 2) and (argc != 3) and (argc != 4))
    {
      printf ("usage: %s infile.lrsx [configuration.lrsx] [ext_wind_file]\n", argv[0]);
      return -1;
    }

  bool start_with_given_configuration = false;
  if ((argc == 3) or (argc == 4))
    {
	  read_permanent_data_file (argv[2]);
	  start_with_given_configuration = true;
    }
  else
    {
      // initialize empty EEPROM data file
      memset ((uint8_t*) permanent_data_file_storage, 0xff,
      EEPROM_FILE_SYSTEM_SIZE * sizeof(uint32_t));
      permanent_data_file.set_memory_to_existing_data (
	  (uint32_t*) permanent_data_file_storage,
	  (uint32_t*) permanent_data_file_storage + EEPROM_FILE_SYSTEM_SIZE);
      start_with_given_configuration = false;
    }

  // constant EEPROM data: every pass starts with this snapshot
  static EEPROM_file_system_node EEPROM_storage_snapshot[EEPROM_FILE_SYSTEM_SIZE];
  memcpy (EEPROM_storage_snapshot, permanent_data_file_storage, sizeof(EEPROM_storage_snapshot));
  const EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> EEPROM_file_system_snapshot = permanent_data_file;
  static config_param_type config_parameters_snapshot[EEPROM_PARAMETER_ID_END];
  memcpy (config_parameters_snapshot, config_parameters, sizeof(config_parameters_snapshot));

  ifstream in_file (argv[1], ios::in | ios::binary | ios::ate);
  if (not in_file.is_open ())
    {
      cout << "Unable to open file";
      return -1;
    }

  // pre-processing: skip the output before takeoff - OUTPUT_START_BEFORE_TAKEOFF_S
  unsigned output_start_sample = 0;
#if OUTPUT_START_BEFORE_TAKEOFF_S > 0
    {
      const unsigned SAMPLES_BEFORE_TAKEOFF = OUTPUT_START_BEFORE_TAKEOFF_S * 100; // 100 Hz
      unsigned takeoff_sample;
      if (find_takeoff_sample (argv[1], takeoff_sample))
	{
	  output_start_sample = takeoff_sample > SAMPLES_BEFORE_TAKEOFF ? takeoff_sample - SAMPLES_BEFORE_TAKEOFF : 0;
	  printf ("Takeoff at sample %u (%.1f min), output starts at sample %u (%.1f min)\n",
		  takeoff_sample, takeoff_sample / 6000.0, output_start_sample, output_start_sample / 6000.0);
	}
      else
	printf ("No takeoff found, all samples are written\n");
    }
#endif

  uint32_t *input_buffer = new uint32_t[MAX_SUPPORTED_RECORD_SIZE_WORDS];
  SIL::multi_pass_t &multi_pass = SIL::multi_pass_t::instance ();

  // multi-pass SIL, see SIL_multi_pass.h
  // The pass loop body is not indented to keep the history of the single-pass code readable.
  for (unsigned pass = 0; pass < SIL_PASSES; ++pass)
  {
  const bool last_pass = (pass + 1 == SIL_PASSES);
  if (SIL_PASSES > 1)
    printf ("\n************ SIL pass %u of %u ************\n", pass + 1, (unsigned) SIL_PASSES);

  // every pass starts with the constant EEPROM data ...
  memcpy (permanent_data_file_storage, EEPROM_storage_snapshot, sizeof(EEPROM_storage_snapshot));
  permanent_data_file = EEPROM_file_system_snapshot;
  memcpy (config_parameters, config_parameters_snapshot, sizeof(config_parameters_snapshot));

  // ... and the algorithms' state at program start
  delete organizer;
  organizer = 0;
  reset_global (temporary_mag_calculation_data);
  compass_calibrator_3D.~compass_calibrator_3D_t ();
  new (&compass_calibrator_3D) compass_calibrator_3D_t (temporary_mag_calculation_data);
  external_compass_calibrator_3D.~compass_calibrator_3D_t ();
  new (&external_compass_calibrator_3D) compass_calibrator_3D_t (temporary_mag_calculation_data);
  reset_global (state_vector);
  reset_global (coordinates);
  reset_global (observations);
  reset_global (supplementary_data);
#if INJECT_EXTERNAL_WIND
  external_wind = float3vector ();
#endif
  multi_pass.begin_pass (pass);

  if (start_with_given_configuration)
    {
      organizer = new organizer_t( coordinates, observations);
      organizer->initialize_before_measurement ();
    }

  ifstream wind_file;
  if( argc == 4)
    {
      wind_file.open( argv[3], ios::in | ios::binary | ios::ate);
      if (not wind_file.is_open ())
        {
          cout << "Unable to open wind file";
          return -1;
        }
      wind_file.seekg (0, ios::beg);
    }

  in_file.clear ();
  in_file.seekg (0, ios::beg);
  unsigned sample_index = 0; // BASIC_SENSOR_DATA / IMU_DATA records, counted as in find_takeoff_sample

#if SIL_PASSES > 1
  // before the 100 Hz update of the given sample: provide the non-causal data of the previous pass
  auto SIL_before_100Hz = [&] (unsigned sample)
    {
      multi_pass.set_sample (sample);
#if INJECT_EXTERNAL_WIND && SIL_INJECT_NONCAUSAL_WIND
      if (not wind_file.is_open ()) // a given wind file has precedence
	{
	  float3vector wind; // zero north: no injection, see navigator.cpp
	  multi_pass.previous (SIL::NONCAUSAL_WIND_NORTH, 0, wind);
	  external_wind = wind;
	}
#endif
    };

  // behind the 100 Hz update: record the causal data of this pass
  auto SIL_after_100Hz = [&] ()
    {
      if (last_pass)
	return;
      const navigator_t &navigator = organizer->get_navigator ();
      const variometer_t &variometer = navigator.get_variometer ();
      const float vario_uncompensated = variometer.get_vario_uncompensated_GNSS ();
      const float speed_compensation = variometer.get_speed_compensation_GNSS ();
      if (navigator.is_airborne ()) // on ground the instant wind is not a wind observation
	multi_pass.record (SIL::WIND_NORTH, navigator.get_instant_wind ());
      multi_pass.record (SIL::VARIO_UNCOMPENSATED, vario_uncompensated);
      multi_pass.record (SIL::SPEED_COMPENSATION, speed_compensation);
      multi_pass.record (SIL::VARIO_TEK, vario_uncompensated + speed_compensation);
#if KALMAN_VARIO_UDU
      if (variometer.vario_UDU_is_valid ())
	multi_pass.record (SIL::VARIO_UDU_TEK, variometer.get_vario_uncompensated_UDU () + speed_compensation);
#endif
    };
#endif

  unsigned records = 0;

  bool success;
  unsigned records_out = 0;
  unsigned x_mag_records = 0;
  unsigned GNSS_sample_number = 0;
  system_state = fake_system_state;
  magnetometer_data_timed_t external_induction_timed;

#if EXPORT_PARQUET_FILE
  bool parquet_with_external_wind = false;
#if INJECT_EXTERNAL_WIND
  parquet_with_external_wind = wind_file.is_open ();
#endif
  const bool parquet_with_noncausal = SIL_PASSES > 1;
  parquet_export_t parquet_file;
  if (last_pass) // only the last pass writes the output
    if (not parquet_file.open ((std::string (argv[1]) + ".parquet").c_str (),
			       parquet_with_external_wind, parquet_with_noncausal))
      cout << "Parquet export disabled\n";

  // time_ms column: UTC time of week, see utc_time_of_week.h
  utc_time_of_week_t utc_time_of_week;
  int64_t basic_sample_clock_ms = 0; // sample clock of the old log format: 10 ms per sample

  // One Parquet row per output sample, column layout see parquet_export.h
  auto export_parquet_record = [&] (int32_t time_ms)
    {
      if (not parquet_file.is_open ())
	return;

      uint32_t record[(sizeof(measurement_data_t) + sizeof(float3vector)
	  + sizeof(D_GNSS_coordinates_t) + sizeof(uint32_t)
	  + sizeof(state_vector_t) + 2 * sizeof(float) + 13 * sizeof(float) + sizeof(int32_t)
	  + 7 * sizeof(float))
	  / sizeof(uint32_t)];
      uint8_t *p = (uint8_t*) record;

      memcpy (p, &observations, sizeof(observations));
      p += sizeof(observations);
      memcpy (p, &(external_induction_timed.induction), sizeof(float3vector));
      p += sizeof(float3vector);
      // copy the GNSS coordinates without the trailing struct padding
      constexpr size_t coordinates_size = offsetof(D_GNSS_coordinates_t, relPosHeading) + sizeof(float);
      memcpy (p, &coordinates, coordinates_size);
      p += coordinates_size;
      memcpy (p, &system_state, sizeof(system_state));
      p += sizeof(system_state);
      memcpy (p, &state_vector, sizeof(state_vector_t));
      p += sizeof(state_vector_t);
#if INJECT_EXTERNAL_WIND
      if (parquet_with_external_wind)
	{
	  memcpy (p, &external_wind, 2 * sizeof(float));
	  p += 2 * sizeof(float);
	}
#endif
      const navigator_t &navigator = organizer->get_navigator ();
      const variometer_t &variometer = navigator.get_variometer ();
      const netto_vario_t &netto = navigator.get_netto_vario ();
      const float variometer_signals[13] =
	{ variometer.get_speed_compensation (3), variometer.get_speed_compensation (4),
	    variometer.get_vario_uncompensated_ins (), navigator.get_speed_compensator_wind ()[DOWN],
	    netto.get_netto_raw (), netto.get_netto_reference (), netto.get_alpha_eff (),
	    variometer.get_vario_pressure_unfiltered (),
	    navigator.get_pressure_vario ().get_vario (), navigator.get_pressure_vario ().get_vario_unfiltered (),
#if KALMAN_VARIO_UDU
	    variometer.get_vario_uncompensated_UDU (), variometer.get_acceleration_correction_UDU (),
	    variometer.get_vario_UDU ()
#else
	    0.0f, 0.0f, 0.0f
#endif
	};
      memcpy (p, variometer_signals, sizeof(variometer_signals));
      p += sizeof(variometer_signals);
      memcpy (p, &time_ms, sizeof(time_ms));
      p += sizeof(time_ms);
      if (parquet_with_noncausal)
	{
	  // non-causal data of the previous pass at this sample, 0 if not available
	  const SIL::channel_t channels[7] =
	    { SIL::NONCAUSAL_WIND_NORTH, SIL::NONCAUSAL_WIND_EAST, SIL::NONCAUSAL_WIND_DOWN,
		SIL::NONCAUSAL_VARIO_UNCOMPENSATED, SIL::NONCAUSAL_SPEED_COMPENSATION, SIL::NONCAUSAL_VARIO_TEK,
		SIL::NONCAUSAL_VARIO_UDU };
	  float noncausal[7];
	  for (unsigned i = 0; i < 7; ++i)
	    if (not multi_pass.previous (channels[i], 0, noncausal[i]))
	      noncausal[i] = 0.0f;
	  memcpy (p, noncausal, sizeof(noncausal));
	  p += sizeof(noncausal);
	}
      parquet_file.append (record, p - (uint8_t*) record);
    };
#endif

  record_header_t record_header;
  unsigned data_size_words;
  unsigned LRSX_file_format_version = 1; // start with default value
  input_data_t new_input;
  int timestamp_TOW = 0; // fake timestamp in lack of a real one

#if PRINT_GNSS_RATE
  int old = 0;
  int delta = 0;
  int old_delta = 0;
#endif

  ensure_EEPROM_parameter_integrity ();

  while (in_file.read ((char*) input_buffer, sizeof(record_header_t)))
    {
      uint32_t *data_start;

      // read the record header
      unsigned bytes_read = in_file.gcount ();
      if (bytes_read != sizeof(record_header_t))
	break; // EOF ?

      record_header = *(record_header_t*) input_buffer;

      data_start = input_buffer + 1;

      // read the record data
      unsigned data_size_bytes = (record_header.total_size - 1)
	  * sizeof(uint32_t);
      in_file.read ((char*) data_start, data_size_bytes);
      if (in_file.gcount () != data_size_bytes)
	break; // EOF ?

      // verify the record's integrity
      data_size_words = flexible_log_file_t::verify_record_get_size (
	  input_buffer, LRSX_file_format_version);

      // the sensor writes the format-switch record already in the new format
      if ((data_size_words == 0) and (record_header.record_type == FILE_FORMAT_VERSION))
	data_size_words = flexible_log_file_t::verify_record_get_size (
	    input_buffer, flexible_log_file_t::FLEXIBLE_LOG_FILE_FORMAT_VERSION);
      if (data_size_words == 0) // error, format not recognized
	{
	  printf ("\nBAD RECORD # %d, WRONG CRC, NODE=%08x \n", records,
		  input_buffer[0]);
	  continue;
	}

#if 0 // monitor advance
      static unsigned linecount = 0;
      printf( "%02x ", record_header.record_type);
      ++linecount;
      if( linecount == 50)
	{
	  linecount = 0;
	  printf( "\n");
	}
#endif

      switch (record_header.record_type)
	{
	case FILE_FORMAT_VERSION:
	  {
	    if( data_size_words == 1)
	      LRSX_file_format_version = input_buffer[1];
	  }
	  break;
// ***********************************************************************************************************
	case FLIGHT_EVENT:
	  {
	    switch (data_size_words)
	      {
	      case 1:
		print_flight_event_info (input_buffer[1], records);
		break;
	      case 2:
		print_flight_event_info (input_buffer[1], buffer[2]);
		break;
	      default:
		printf ("\nBAD RECORD # %d, NODE=%08x \n", records, input_buffer[0]);
		break;
	      }
	    if( (organizer != 0) and ( (event)( input_buffer[1] & 0xff) == CAN_COMMAND_RECEIVED))
	      {
	      // feed any command to the organizer and report it's response
	      bool result = organizer->on_command( (communicator_command_t)((input_buffer[1] & 0xff00) >> 8));
		printf ("SIM CMD Response: %s\n", result ? "true" : "false");
	      }
	  }
	  break;
// ***********************************************************************************************************
	case EEPROM_FILE:
	  {
	    if (start_with_given_configuration) // ignore this record
	      break;

	    {
		    memset ((uint8_t*) permanent_data_file_storage, 0xff,
		    EEPROM_FILE_SYSTEM_SIZE * sizeof(uint32_t));
		    memcpy (permanent_data_file_storage, (uint8_t*) (input_buffer + 1),
			    data_size_words * sizeof(uint32_t));
		    permanent_data_file.set_free_space ();
		    permanent_data_file.setup_registry ();
		    success = permanent_data_file.is_consistent ();
		    if (not success)
		      {
			cout << "EEPROM data entry not consistent\n";
			return -1;
		      }

		    cout << "EEPROM data read:\n";
		    permanent_data_file.dump_all_entries ();
	      }

	    if( organizer == 0)
	      organizer = new organizer_t( coordinates, observations);

	    organizer->initialize_before_measurement ();

	  }
	  break;
// ***********************************************************************************************************
	case EEPROM_FILE_RECORD:
	  {
	    if (start_with_given_configuration)
	      break;

	    EEPROM_file_system_node *candidate =
		(EEPROM_file_system_node*) data_start;
	    if (not EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID>::node_is_consistent (
		candidate))
	      {
		printf (" EEPROM data file (id = %d sz= %d) not consistent\n",
			candidate->id, candidate->size);
		return -1;
	      }
	    EEPROM_file_system_node::ID_t id = candidate->id;

	    permanent_data_file.store_data (id, candidate->size - 1,
					    (void*) (candidate + 1));
	    printf ("id= %d val = %e\n", id, *(float*) (candidate + 1));

	    if (id == 43)
	      {
		success = permanent_data_file.is_consistent ();

		if (not success)
		  {
		    cout << "EEPROM data entry not consistent\n";
		    return -1;
		  }

		if( organizer == 0)
		  organizer = new organizer_t( coordinates, observations);

		organizer->initialize_before_measurement ();
	      }

	  }
	  break;
// ***********************************************************************************************************
	case LARUS_DESCRIPTION:
	  {
	    printf ("\nFirmware: %s\n", (char*) (input_buffer + 1));
	    printf ("Larus ID:\n%08x%08x%08x%08x\n", input_buffer[9],
		    input_buffer[10], input_buffer[11], input_buffer[12]);
	    printf ("Flash SHA256:\n%08x%08x%08x%08x\n%08x%08x%08x%08x\n\n",
		    input_buffer[13], input_buffer[14], input_buffer[15],
		    input_buffer[16], input_buffer[17], input_buffer[18],
		    input_buffer[19], input_buffer[20]);
	  }
	  break;
// ***********************************************************************************************************
	case BASIC_SENSOR_DATA:
	  {
	    const bool write_output = sample_index++ >= output_start_sample;
#if INJECT_EXTERNAL_WIND
	    if( wind_file.is_open())
	      {
		float wind[3] = {0};

		if( not wind_file.read ((char*) & wind, 2 * sizeof(float32_t)))
		    break;
		external_wind = wind;
	      }
#endif
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    if (data_size_words * sizeof(uint32_t) == sizeof(observations))
	      memcpy ((uint8_t*) &observations, (uint8_t*) data_start,
		      data_size_words * sizeof(uint32_t));
	    else
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    // simulate LRSX V2.0 measurements taking the observations data
	    imu_data_timed_t imu_data;

	    imu_data.acc = observations.acc;
	    imu_data.mag = observations.mag;
	    imu_data.gyro = observations.gyro;
	    imu_data.timestamp = timestamp_TOW;
	    new_input.type = IMU_DATA;
	    new_input.data = &imu_data;
#if SIL_PASSES > 1
	    SIL_before_100Hz (sample_index - 1);
#endif
	    organizer->on_new_information (new_input);
#if SIL_PASSES > 1
	    SIL_after_100Hz ();
#endif

	    pressure_data_timed_t pressure_record;
	    pressure_record.absolute_pressure = observations.static_pressure;
	    pressure_record.dynamic_pressure = observations.pitot_pressure;
	    pressure_record.timestamp = timestamp_TOW;
	    new_input.type = PRESSURE_DATA;
	    new_input.data = &pressure_record;
	    organizer->on_new_information (new_input);

	    supplementary_data_t supp_data;
	    supp_data.sensor_temperature = observations.static_sensor_temperature;
	    supp_data.supply_voltage = observations.supply_voltage;
	    new_input.type = SUPPLEMENTARY_DATA;
	    new_input.data = &supp_data;
	    organizer->on_new_information (new_input);

	    timestamp_TOW += 10; // ms
	    ++records;

#if EXPORT_PARQUET_FILE
	    const int32_t time_ms = utc_time_of_week.on_sample (basic_sample_clock_ms); // keep the clock running
	    basic_sample_clock_ms += 10;
#endif
	    if (not write_output)
	      break;

	    organizer->report_data (state_vector);
#if EXPORT_PARQUET_FILE
	    export_parquet_record (time_ms);
#endif
	    ++records_out;
	  }
	  break;
// ***********************************************************************************************************
	case IMU_DATA:
	  {
	    const bool write_output = sample_index++ >= output_start_sample;
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    imu_data_timed_t imu_data;

	    if (data_size_words * sizeof(uint32_t) == sizeof(imu_data))
	      memcpy ((uint8_t*) &imu_data, (uint8_t*) data_start,
		      data_size_words * sizeof(uint32_t));
	    else
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    observations.acc = imu_data.acc;
	    observations.mag = imu_data.mag;
	    observations.gyro = imu_data.gyro;
	    timestamp_TOW = imu_data.timestamp;

	    new_input.type = IMU_DATA;
	    new_input.data = &imu_data;
#if SIL_PASSES > 1
	    SIL_before_100Hz (sample_index - 1);
#endif
	    organizer->on_new_information (new_input);
#if SIL_PASSES > 1
	    SIL_after_100Hz ();
#endif

	    ++records;

#if EXPORT_PARQUET_FILE
	    const int32_t time_ms = utc_time_of_week.on_sample (imu_data.timestamp); // keep the clock running
#endif
	    if (not write_output)
	      break;

	    organizer->report_data ( state_vector);
#if EXPORT_PARQUET_FILE
	    export_parquet_record (time_ms);
#endif
	    ++records_out;
	  }
	  break;
// ***********************************************************************************************************
	case SUPPLEMENTARY_DATA:
	  {
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    supplementary_data_t supp_data;
	    if (data_size_words * sizeof(uint32_t)
		== sizeof(supplementary_data_t))
	      memcpy ((uint8_t*) &supp_data, (uint8_t*) data_start,
		      data_size_words * sizeof(uint32_t));
	    else
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    observations.supply_voltage = supp_data.supply_voltage;
	    observations.static_sensor_temperature =
		supp_data.sensor_temperature;

	    new_input.type = SUPPLEMENTARY_DATA;
	    new_input.data = &supp_data;
	    organizer->on_new_information (new_input);

	  }
	  break;
// ***********************************************************************************************************
	case PRESSURE_DATA:
	  {
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    pressure_data_timed_t pressure_record;

	    if (data_size_words * sizeof(uint32_t)
		== sizeof(pressure_data_timed_t))
	      memcpy ((uint8_t*) &pressure_record, (uint8_t*) data_start,
		      data_size_words * sizeof(uint32_t));
	    else
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    new_input.type = PRESSURE_DATA;
	    new_input.data = &pressure_record;
	    organizer->on_new_information (new_input);

	    observations.static_pressure = pressure_record.absolute_pressure;
	    observations.pitot_pressure = pressure_record.dynamic_pressure;

	  }
	  break;
// ***********************************************************************************************************
	case MAGNETOMETER_DATA:
	  {
	    if( organizer == 0) // need to wait until we are initialized
	      break;

#if HONORIZE_EXTERNAL_INDUCTION
	    if (data_size_words * sizeof(uint32_t) == sizeof(float3vector))
	      {
		// no timestamp (older data)
		memcpy ((uint8_t*) &(external_induction_timed), (uint8_t*) data_start, sizeof(float3vector));
		external_induction_timed.timestamp = timestamp_TOW;
	      }
	    else if(	(data_size_words * sizeof(uint32_t) == sizeof(external_induction_timed)))
	      {
		  memcpy ((uint8_t*) &(external_induction_timed), (uint8_t*) data_start, sizeof(external_induction_timed));
	      }
	    else
	      {
		printf ("\nBAD RECORD, HEAD=%08x\n", input_buffer[0]);
		continue;
	      }

	    new_input.type = MAGNETOMETER_DATA;
	    new_input.data = &external_induction_timed;
	    organizer->on_new_information (new_input);

	    ++x_mag_records;

	    system_state |= EXTERNAL_MAGNETOMETER_AVAILABLE;
#else
	system_state &= ~EXTERNAL_MAGNETOMETER_AVAILABLE;
#endif
	  }
	  break;
// ***********************************************************************************************************
	case D_GNSS_DATA:
	  {
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    assert(
		(record_header.total_size - 1) * sizeof(uint32_t)
		    == sizeof(D_GNSS_coordinates_t));
	    memcpy ((uint8_t*) &(coordinates), (uint8_t*) (input_buffer + 1),
		    data_size_words * sizeof(uint32_t));

	    new_input.type = D_GNSS_DATA;
	    new_input.data = &coordinates;
	    organizer->on_new_information (new_input);
#if EXPORT_PARQUET_FILE
	    utc_time_of_week.on_GNSS (coordinates);
#endif

	    state_vector.satfix = coordinates.sat_fix_type;

	    timestamp_TOW =
		coordinates.day * 24
		+ coordinates.hour;
	    timestamp_TOW =
		timestamp_TOW * 3600
		+ coordinates.minute * 60
		+ coordinates.second;
	    timestamp_TOW =
		timestamp_TOW * 1000
		+ coordinates.nano / 1000000;

	    ++GNSS_sample_number;
#if PRINT_GNSS_RATE
	      delta = coordinates.nano - old;
	      if( delta < 0)
		delta += 1000000000;

	      if( delta != old_delta)
		{
		  old_delta = delta;
		  printf("@ %d GNSS rate: %3.6f\n", timestamp_TOW, delta);
		}
	      old = coordinates.nano;
#endif
	  }
	  break;
// ***********************************************************************************************************
	case GNSS_DATA:
	  {
	    if( organizer == 0) // need to wait until we are initialized
	      break;

	    assert(
		(record_header.total_size - 1) * sizeof(uint32_t)
		    == sizeof(GNSS_coordinates_t));

	    memcpy ((uint8_t*) &(coordinates), (uint8_t*) (input_buffer + 1),
		    data_size_words * sizeof(uint32_t));

	    new_input.type = D_GNSS_DATA; // always report as d-GNSS !
	    new_input.data = &coordinates;
	    organizer->on_new_information (new_input);
#if EXPORT_PARQUET_FILE
	    utc_time_of_week.on_GNSS (coordinates);
#endif

	    state_vector.satfix = coordinates.sat_fix_type;

	    timestamp_TOW =
		coordinates.day * 24
		+ coordinates.hour;
	    timestamp_TOW =
		timestamp_TOW * 3600
		+ coordinates.minute * 60
		+ coordinates.second;
	    timestamp_TOW =
		timestamp_TOW * 1000
		+ coordinates.nano / 1000000;

	    ++GNSS_sample_number;
#if PRINT_GNSS_RATE
	      float delta = coordinates.nano - old;
	      if( delta < 0)
		delta += 1000000000;

	      if( delta != old_delta)
		{
		  old_delta = delta;
		  printf("@ %d GNSS rate: %3.6f\n", timestamp_TOW, delta);
		}
	      old = coordinates.nano;
#endif
	  }
	  break;
// ***********************************************************************************************************
	case SENSOR_STATUS:
	  {
	    if(record_header.total_size == 2)
	      system_state = *input_buffer;
	      else
		printf ("\nRECORD IGNORED, HEAD=%08x\n", input_buffer[0]);
	  }
	  break;
	}
    }

  organizer->cleanup_after_landing(); // latest here

  printf ("\n%d records in, %d ext_mag_records,  %d records out\n", records,
	  x_mag_records, records_out);
#if EXPORT_PARQUET_FILE
  parquet_file.close (); // explicitly: exit() below skips destructors
#endif

  if (not last_pass)
    {
      // derive the non-causal data for the next pass from this pass
      multi_pass.end_pass ();
      float vario_tc = SIL_NONCAUSAL_VARIO_TC > 0.0f ? SIL_NONCAUSAL_VARIO_TC : configuration (VARIO_TC);
      if (not (vario_tc > 0.0f))
	vario_tc = DEFAULT_VARIO_TC;
      for (unsigned i = 0; i < 3; ++i)
	multi_pass.derive_gaussian ((SIL::channel_t) (SIL::WIND_NORTH + i),
				    (SIL::channel_t) (SIL::NONCAUSAL_WIND_NORTH + i),
				    SIL_NONCAUSAL_WIND_TC / FAST_SAMPLING_TIME);
      multi_pass.derive_zero_phase_pt2 (SIL::VARIO_UNCOMPENSATED, SIL::NONCAUSAL_VARIO_UNCOMPENSATED, FAST_SAMPLING_TIME / vario_tc);
      multi_pass.derive_zero_phase_pt2 (SIL::SPEED_COMPENSATION, SIL::NONCAUSAL_SPEED_COMPENSATION, FAST_SAMPLING_TIME / vario_tc);
      multi_pass.derive_zero_phase_pt2 (SIL::VARIO_TEK, SIL::NONCAUSAL_VARIO_TEK, FAST_SAMPLING_TIME / vario_tc);
      // Gaussian given by its full width at half maximum: sigma = FWHM / ( 2 sqrt( 2 ln 2))
      multi_pass.derive_gaussian (SIL::VARIO_UDU_TEK, SIL::NONCAUSAL_VARIO_UDU,
				  SIL_NONCAUSAL_VARIO_UDU_FWHM / ( 2.0 * sqrt( 2.0 * log( 2.0))) / FAST_SAMPLING_TIME,
				  1); // no decimation: sigma is only 42 samples
      continue;
    }
  } // pass loop

  char buf[512];
  strcpy (buf, argv[1]);
  char *p = strrchr (buf, '/');
  if (p == 0)
    exit (1);
  *p = 0;
  write_EEPROM_dump (buf);
  write_permanent_data_file (argv[1]);

  exit (0);
}

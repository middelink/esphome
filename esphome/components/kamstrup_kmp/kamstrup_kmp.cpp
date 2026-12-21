#include "kamstrup_kmp.h"

#include "esphome/core/application.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/progmem.h"

namespace esphome::kamstrup_kmp {

ESPHOME_LOG_TAG(TAG, "kamstrup_kmp");

// KMP units indexed by unit code; the empty first entry doubles as the fallback for unknown codes
PROGMEM_STRING_TABLE(KmpUnits, "", "Wh", "kWh", "MWh", "GWh", "J", "kJ", "MJ", "GJ", "Cal", "kCal", "Mcal", "Gcal",
                     "varh", "kvarh", "Mvarh", "Gvarh", "VAh", "kVAh", "MVAh", "GVAh", "kW", "kW", "MW", "GW", "kvar",
                     "kvar", "Mvar", "Gvar", "VA", "kVA", "MVA", "GVA", "V", "A", "kV", "kA", "C", "K", "l", "m3",
                     "l/h", "m3/h", "m3xC", "ton", "ton/h", "h", "hh:mm:ss", "yy:mm:dd", "yyyy:mm:dd", "mm:dd", "",
                     "bar", "RTC", "ASCII", "m3 x 10", "ton x 10", "GJ x 10", "minutes", "Bitfield", "s", "ms", "days",
                     "RTC-Q", "Datetime");

void KamstrupKMPComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "kamstrup_kmp:");
  LOG_UPDATE_INTERVAL(this);

  LOG_SENSOR("  ", "Heat Energy", this->heat_energy_sensor_);
  LOG_SENSOR("  ", "Power", this->power_sensor_);
  LOG_SENSOR("  ", "Temperature 1", this->temp1_sensor_);
  LOG_SENSOR("  ", "Temperature 2", this->temp2_sensor_);
  LOG_SENSOR("  ", "Temperature Difference", this->temp_diff_sensor_);
  LOG_SENSOR("  ", "Flow", this->flow_sensor_);
  LOG_SENSOR("  ", "Volume", this->volume_sensor_);

  for (const auto &custom : this->custom_sensors_) {
    LOG_SENSOR("  ", "Custom Sensor", custom.sensor);
    ESP_LOGCONFIG(TAG, "    Command: 0x%04X", custom.command);
  }
}

void KamstrupKMPComponent::update() {
  if (this->heat_energy_sensor_ != nullptr) {
    this->command_queue_.push(CMD_HEAT_ENERGY);
  }

  if (this->power_sensor_ != nullptr) {
    this->command_queue_.push(CMD_POWER);
  }

  if (this->temp1_sensor_ != nullptr) {
    this->command_queue_.push(CMD_TEMP1);
  }

  if (this->temp2_sensor_ != nullptr) {
    this->command_queue_.push(CMD_TEMP2);
  }

  if (this->temp_diff_sensor_ != nullptr) {
    this->command_queue_.push(CMD_TEMP_DIFF);
  }

  if (this->flow_sensor_ != nullptr) {
    this->command_queue_.push(CMD_FLOW);
  }

  if (this->volume_sensor_ != nullptr) {
    this->command_queue_.push(CMD_VOLUME);
  }

  for (const auto &custom : this->custom_sensors_) {
    this->command_queue_.push(custom.command);
  }
}

void KamstrupKMPComponent::loop() {
  const uint32_t now = App.get_loop_component_start_time();
  switch (this->state_) {
    case State::STATE_IDLE:
      if (!this->command_queue_.empty()) {
        this->current_command_ = this->command_queue_.front();
        this->command_queue_.pop();
        this->discard_available();
        this->send_command_(this->current_command_);
        this->state_ = State::STATE_SEARCHING;
        this->last_read_time_ = now;
      }
      break;

    case State::STATE_SEARCHING:
    case State::STATE_READING:
    case State::STATE_READ_ESCAPE:
      // Handle RX non-blockingly
      while (this->available()) {
        uint8_t data = this->read();
        this->last_read_time_ = now;  // Reset timeout on new data

        // 0x40 always restarts the current frame.
        if (data == 0x40) {
          this->rx_buffer_.clear();
          this->state_ = State::STATE_READING;
          continue;
        }
        if (this->state_ == State::STATE_SEARCHING) {
          continue;
        }

        if (this->state_ == State::STATE_READ_ESCAPE) {
          this->rx_buffer_.push_back(data ^ 0xFF);
          this->state_ = State::STATE_READING;
        } else if (data == 0x1B) {  // ESCape
          this->state_ = State::STATE_READ_ESCAPE;
        } else if (data == 0x0D) {  // End of Message
          this->parse_command_message_(this->current_command_, this->rx_buffer_.data(),
                                       static_cast<int>(this->rx_buffer_.size()));
          this->state_ = State::STATE_IDLE;
          return;
        } else if (this->rx_buffer_.size() >= RX_BUFFER_SIZE) {
          ESP_LOGW(TAG, "Buffer overflow, resetting.");
          this->rx_buffer_.clear();
          this->state_ = State::STATE_SEARCHING;
        } else {
          this->rx_buffer_.push_back(data);
        }
      }

      // Handle Timeout
      if (now - this->last_read_time_ > 250) {
        ESP_LOGE(TAG, "Timeout waiting for Kamstrup response");
        this->state_ = State::STATE_IDLE;
      }
      break;
  }
}

void KamstrupKMPComponent::send_command_(uint16_t command) {
  // Raw frame for CRC calculation (5 bytes message + 2 bytes CRC)
  uint8_t frame[7];

  frame[0] = 0x3F;
  frame[1] = 0x10;
  frame[2] = 0x01;
  put_be16(frame + 3, command);
  put_be16(frame + 5, crc16be(frame, sizeof(frame) - 2));

  // Prepare actual TX message: prefix + stuffed payload/CRC + EOM
  uint8_t tx_msg[20];
  int tx_msg_len = 1;
  tx_msg[0] = 0x80;  // prefix

  for (uint8_t ch : frame) {
    if (ch == 0x06 || ch == 0x0d || ch == 0x1b || ch == 0x40 || ch == 0x80) {
      if (tx_msg_len + 2 >= static_cast<int>(sizeof(tx_msg))) {
        ESP_LOGE(TAG, "TX message overflow");
        return;
      }
      tx_msg[tx_msg_len++] = 0x1b;
      tx_msg[tx_msg_len++] = ch ^ 0xff;
    } else {
      if (tx_msg_len + 1 >= static_cast<int>(sizeof(tx_msg))) {
        ESP_LOGE(TAG, "TX message overflow");
        return;
      }
      tx_msg[tx_msg_len++] = ch;
    }
  }

  tx_msg[tx_msg_len++] = 0x0D;  // EOM

  this->write_array(tx_msg, tx_msg_len);
}

void KamstrupKMPComponent::parse_command_message_(uint16_t command, const uint8_t *msg, int msg_len) {
  // Validate CRC; a frame shorter than the CRC itself has nothing to check
  if (msg_len < 2 || crc16be(msg, msg_len - 2) != encode_uint16(msg[msg_len - 2], msg[msg_len - 1])) {
    ESP_LOGE(TAG, "Received invalid message (CRC mismatch)");
    return;
  }

  // Validate the message
  if (msg_len < 8) {
    ESP_LOGE(TAG, "Received invalid message (message too small)");
    return;
  }

  if (msg[0] != 0x3F || msg[1] != 0x10) {
    ESP_LOGE(TAG, "Received invalid message (invalid header received 0x%02X%02X, expected 0x3F10)", msg[0], msg[1]);
    return;
  }

  uint16_t recv_command = encode_uint16(msg[2], msg[3]);
  if (recv_command != command) {
    ESP_LOGE(TAG, "Received invalid message (invalid unexpected command received 0x%04X, expected 0x%04X)",
             recv_command, command);
    return;
  }

  uint8_t unit_idx = msg[4];
  uint8_t mantissa_range = msg[5];

  if (mantissa_range > 4 || msg_len < 7 + mantissa_range) {
    ESP_LOGE(TAG, "Received invalid message (mantissa size %d, msg_len %d)", mantissa_range, msg_len);
    return;
  }

  // Calculate exponent
  int8_t exp_val = msg[6] & 0x3F;
  if (msg[6] & 0x40) {
    exp_val = -exp_val;
  }
  float exponent = pow10_int(exp_val);
  if (msg[6] & 0x80) {
    exponent = -exponent;
  }

  // Calculate mantissa
  uint32_t mantissa = 0;
  for (int i = 0; i < mantissa_range; i++) {
    mantissa <<= 8;
    mantissa |= msg[i + 7];
  }

  // Calculate the actual value
  float value = mantissa * exponent;

  // Set sensor value
  this->set_sensor_value_(command, value, unit_idx);
}

void KamstrupKMPComponent::set_sensor_value_(uint16_t command, float value, uint8_t unit_idx) {
  // Standard sensors
  if (command == CMD_HEAT_ENERGY && this->heat_energy_sensor_ != nullptr) {
    this->heat_energy_sensor_->publish_state(value);
  } else if (command == CMD_POWER && this->power_sensor_ != nullptr) {
    this->power_sensor_->publish_state(value);
  } else if (command == CMD_TEMP1 && this->temp1_sensor_ != nullptr) {
    this->temp1_sensor_->publish_state(value);
  } else if (command == CMD_TEMP2 && this->temp2_sensor_ != nullptr) {
    this->temp2_sensor_->publish_state(value);
  } else if (command == CMD_TEMP_DIFF && this->temp_diff_sensor_ != nullptr) {
    this->temp_diff_sensor_->publish_state(value);
  } else if (command == CMD_FLOW && this->flow_sensor_ != nullptr) {
    this->flow_sensor_->publish_state(value);
  } else if (command == CMD_VOLUME && this->volume_sensor_ != nullptr) {
    this->volume_sensor_->publish_state(value);
  }

  // Custom sensors
  for (const auto &custom : this->custom_sensors_) {
    if (command == custom.command) {
      custom.sensor->publish_state(value);
    }
  }

  ESP_LOGD(TAG, "Received value for command 0x%04X: %.3f [%s]", command, value,
           LOG_STR_ARG(KmpUnits::get_log_str(unit_idx, 0)));
}

}  // namespace esphome::kamstrup_kmp

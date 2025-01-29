#pragma once
#include <cstddef>

#include "hardware_interface/handle.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosidl_typesupport_cpp/type_support_map.h"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"

template <class MSG_TYPE>
class MessageHandles {
 private:
  rclcpp::Logger logger_;
  std::vector<std::shared_ptr<hardware_interface::Handle>> handles_;
  std::vector<std::unique_ptr<double>> memories_;
  std::vector<std::function<double()>> get_message_funs_;
  std::vector<std::function<void(const double &)>> set_message_funs_;
  MSG_TYPE msg_data_;

  void add_msg_field_to_state_interfaces(const std::string &interface_prefix,
                                         const std::string &interface_name,
                                         const std::function<double()> &get_message_fun,
                                         const std::function<void(const double &)> &set_message_fun) {
    memories_.push_back(std::make_unique<double>(0.0));
    handles_.push_back(
        std::make_shared<hardware_interface::Handle>(interface_prefix, interface_name, memories_.back().get()));
    get_message_funs_.push_back(get_message_fun);
    set_message_funs_.push_back(set_message_fun);
  };

  void add_msg_members_to_state_interfaces(const rosidl_typesupport_introspection_cpp::MessageMembers *message_members,
                                           const std::string & prefix,
                                           const uint32_t & pre_offset = 0) {
    for (unsigned int field_idx = 0; field_idx < message_members->member_count_; field_idx++) {
      const rosidl_typesupport_introspection_cpp::MessageMember *message_member = message_members->members_ + field_idx;
      // hardware_interface::Handle state_interface(message_members->message_name_, message_member->name_, )


      //     INFO from:
      //     https://github.com/osrf/dynamic_message_introspection/blob/main/dynmsg/src/msg_parser_cpp.cpp
      //     There isn't a "is_sequence" flag in the introspection data. It has to be inferred from several
      //     flags:
      //
      //     fixed-length array:
      //       is_array == true
      //       array_size > 0
      //       is_upper_bound == false
      //     bounded_sequence (has a maximum size but may be smaller):
      //       is_array == true
      //       array_size > 0
      //       is_upper_bound == true
      //     unbounded_sequence (no maximum size):
      //       is_array == true
      //       array_size == 0
      //       is_upper_bound == false
      if (message_member->is_array_ && message_member->array_size_ > 0) {
        switch (message_member->type_id_) {
          case rosidl_typesupport_introspection_cpp::ROS_TYPE_BOOLEAN:
            for (unsigned int idx = 0; idx < message_member->array_size_; idx++) {
              add_msg_field_to_state_interfaces(
                  prefix + "/" + std::string(message_member->name_),
                  std::to_string(idx),
                  [this, message_member, pre_offset, idx]() -> double {
                    return *(reinterpret_cast<const bool *>((*(message_member->get_const_function))(
                        reinterpret_cast<const std::byte *>(&msg_data_) + pre_offset + message_member->offset_, idx)));
                  },
                  [this, message_member, pre_offset, idx](const double &value) {
                    *reinterpret_cast<bool *>((*(message_member->get_function))(
                        reinterpret_cast<std::byte *>(&msg_data_) + pre_offset + message_member->offset_, idx)) = value;
                  });
            }
            break;
          case rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE:
            for (unsigned int idx = 0; idx < message_member->array_size_; idx++) {
                            add_msg_field_to_state_interfaces(
                  prefix + "/" + std::string(message_member->name_),
                  std::to_string(idx),
                  [this, message_member, pre_offset, idx]() -> double {
                    return *(reinterpret_cast<const double *>((*(message_member->get_const_function))(
                        reinterpret_cast<const std::byte *>(&msg_data_) + pre_offset + message_member->offset_, idx)));
                  },
                  [this, message_member, pre_offset, idx](const double &value) {
                    *reinterpret_cast<double *>((*(message_member->get_function))(
                        reinterpret_cast<std::byte *>(&msg_data_) + pre_offset + message_member->offset_, idx)) = value;
                  });
            }
            break;
          default:
            RCLCPP_WARN(logger_,
                        "Array message field %s with type %i is not supported yet, skipping this field",
                        message_member->name_,
                        message_member->type_id_);
            break;
        }
      } else if (!message_member->is_array_) {
        switch (message_member->type_id_) {
          case rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE:  // Nested message
            add_msg_members_to_state_interfaces(
                static_cast<const rosidl_typesupport_introspection_cpp::MessageMembers *>(
                    message_member->members_->data),
                prefix + "/" + std::string(message_member->name_),
                pre_offset + message_member->offset_);
            continue;
            break;
          case rosidl_typesupport_introspection_cpp::ROS_TYPE_BOOLEAN:
            add_msg_field_to_state_interfaces(
                prefix,
                std::string(message_member->name_),
                [this, message_member, pre_offset]() -> double {
                  return *reinterpret_cast<bool *>(reinterpret_cast<std::byte *>(&msg_data_) + pre_offset
                                                   + message_member->offset_);
                },
                [this, message_member, pre_offset](const double &value) {
                  *reinterpret_cast<bool *>(reinterpret_cast<std::byte *>(&msg_data_) + pre_offset
                                            + message_member->offset_) = value;
                });
            break;
          case rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE:
                      add_msg_field_to_state_interfaces(
                prefix,
                std::string(message_member->name_),
                [this, message_member, pre_offset]() -> double {
                  return *reinterpret_cast<double *>(reinterpret_cast<std::byte *>(&msg_data_) + pre_offset
                                                   + message_member->offset_);
                },
                [this, message_member, pre_offset](const double &value) {
                  *reinterpret_cast<double *>(reinterpret_cast<std::byte *>(&msg_data_) + pre_offset
                                            + message_member->offset_) = value;
                });
            break;
          default:
            RCLCPP_WARN(logger_,
                        "Unary message field %s%s with type %i is not supported yet, skipping this field",
                        prefix.c_str(),
                        message_member->name_,
                        message_member->type_id_);
            break;
        }
      } else {
        RCLCPP_WARN(logger_,
                    "Message field %s%s with type %i is unbounded array, which is currently not supported",
                    prefix.c_str(),
                    message_member->name_,
                    message_member->type_id_);
      }
    }
  };

 protected:
  MessageHandles(const MSG_TYPE &init_msg, const rclcpp::Logger &logger, const std::string &name_prefix)
      : logger_(logger), msg_data_(init_msg) {
    const rosidl_message_type_support_t *type_support =
        rosidl_typesupport_cpp::get_message_type_support_handle<MSG_TYPE>();
    type_support = type_support->func(type_support, "rosidl_typesupport_introspection_cpp");
    // type_support = type_support->func(type_support, type_support->typesupport_identifier);
    //  Iterate through all message members
    const rosidl_typesupport_introspection_cpp::MessageMembers *message_members =
        static_cast<const rosidl_typesupport_introspection_cpp::MessageMembers *>(type_support->data);
    add_msg_members_to_state_interfaces(message_members, name_prefix);
  };

  virtual const MSG_TYPE& GetMsg() {
    // Updates the msg struct from the handles and than returns it
    for (unsigned int i = 0; i < handles_.size(); i++) {
      double value;
      if (handles_[i]->get_value(value)) {
        set_message_funs_[i](value);
      } else {
        RCLCPP_ERROR(logger_, "Could not get value of %s", handles_[i]->get_name().c_str());
      }
    }
    return msg_data_;
  };

  virtual void SetMsg(const MSG_TYPE &msg) {
    // Updates the msg struct and then updates the handles accordingly
    msg_data_ = msg;
    for (unsigned int i = 0; i < handles_.size(); i++) {
      double value = get_message_funs_[i]();
      if (!handles_[i]->set_value(value)) {
        RCLCPP_ERROR(logger_, "Could not set value of %s", handles_[i]->get_name().c_str());
      }
    }
  }
  const std::vector<std::shared_ptr<hardware_interface::Handle>> &GetHandles() { return handles_; };
};

template <class MSG_TYPE>
class MsgState : public MessageHandles<MSG_TYPE> {
 private:
  std::vector<hardware_interface::StateInterface::SharedPtr> state_interfaces_;

 public:
  MsgState(const MSG_TYPE &init_msg, const rclcpp::Logger &logger, const std::string &name_prefix)
      : MessageHandles<MSG_TYPE>(init_msg, logger, name_prefix) {
    state_interfaces_.resize(MessageHandles<MSG_TYPE>::GetHandles().size());
    for (unsigned int i = 0; i < MessageHandles<MSG_TYPE>::GetHandles().size(); i++) {
      state_interfaces_[i] =
          std::static_pointer_cast<hardware_interface::StateInterface>(MessageHandles<MSG_TYPE>::GetHandles()[i]);
    }
  };

  void UpdateMsg(const MSG_TYPE &msg) { MessageHandles<MSG_TYPE>::SetMsg(msg); };

  const std::vector<hardware_interface::StateInterface::SharedPtr> &GetStateInterfaces() { return state_interfaces_; }
};

template <class MSG_TYPE>
class MsgCmd : public MessageHandles<MSG_TYPE> {
 private:
  std::vector<hardware_interface::CommandInterface::SharedPtr> cmd_interfaces;

 public:
  MsgCmd(const MSG_TYPE &init_msg, const rclcpp::Logger &logger, const std::string &name_prefix)
      : MessageHandles<MSG_TYPE>(init_msg, logger, name_prefix) {
    cmd_interfaces.resize(MessageHandles<MSG_TYPE>::GetHandles().size());
    for (unsigned int i = 0; i < MessageHandles<MSG_TYPE>::GetHandles().size(); i++) {
      cmd_interfaces[i] =
          (std::static_pointer_cast<hardware_interface::CommandInterface>(MessageHandles<MSG_TYPE>::GetHandles()[i]));
    }
  };

  const MSG_TYPE &GetMsg() override { return MessageHandles<MSG_TYPE>::GetMsg(); };

  const std::vector<hardware_interface::CommandInterface::SharedPtr> &GetCmdInterfaces() { return cmd_interfaces; }
};
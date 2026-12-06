#include "rj_referee/referee_base.hpp"

namespace referee {

RefereeBase::RefereeBase(const std::string& name) : Node{name} {
    auto keep_latest = rclcpp::QoS(1).transient_local();

    team_color_pub_ = create_publisher<TeamColorMsg>(referee::topics::kTeamColorTopic, keep_latest);
    goalie_id_pub_ = create_publisher<GoalieMsg>(referee::topics::kGoalieTopic, keep_latest);
    our_team_info_pub_ =
        create_publisher<TeamInfo::Msg>(referee::topics::kOurInfoTopic, keep_latest);
    their_team_info_pub_ =
        create_publisher<TeamInfo::Msg>(referee::topics::kTheirInfoTopic, keep_latest);
    play_state_pub_ =
        create_publisher<PlayState::Msg>(referee::topics::kPlayStateTopic, keep_latest);
    match_state_pub_ =
        create_publisher<MatchState::Msg>(referee::topics::kMatchStateTopic, keep_latest);

    pub_timer_ = create_wall_timer(100ms, [this]() { send(); });

    game_settings_pub_ = create_publisher<GameSettings::Msg>(referee::topics::kGameSettingsTopic,
                                                             rclcpp::QoS(1).transient_local());

    set_game_settings_srv_ = create_service<SetGameSettingsSrv>(
        referee::topics::kGameSettingsSrv,
        [this](SetGameSettingsSrv::Request::SharedPtr request,
               SetGameSettingsSrv::Response::SharedPtr /*response*/) {
            game_settings_ = request->game_settings;
            has_game_settings_ = true;
            game_settings_pub_->publish(game_settings_);
            send();
        });

    world_state_sub_ = create_subscription<WorldState::Msg>(
        vision_filter::topics::kWorldStateTopic, rclcpp::QoS(1),
        [this](WorldState::Msg::ConstSharedPtr msg) {
            WorldState world_state;
            rclcpp::TypeAdapter<WorldState, WorldState::Msg>::convert_to_custom(*msg, world_state);
            if (spin_kick_detector(world_state.ball.position)) {
                send();
            }
        });

    field_dimensions_sub_ = create_subscription<FieldDimensions::Msg>(
        vision_filter::topics::kFieldDimensionsTopic, rclcpp::QoS(1).transient_local(),
        [this](FieldDimensions::Msg::ConstSharedPtr msg) {
            field_dimensions_ = *msg;
            has_field_dimensions_ = true;
            send();
        });
}

void RefereeBase::set_period(MatchState::Period period) { match_state_.period = period; }

void RefereeBase::set_stage_time_left(RJ::Seconds stage_time_left) {
    match_state_.stage_time_left = stage_time_left;
}

void RefereeBase::set_team_name(const std::string& name) {
    our_name_ = name;

    update_team_color_from_names();
}

void RefereeBase::set_team_info(const TeamInfo& blue, const TeamInfo& yellow) {
    blue_info_ = blue;
    yellow_info_ = yellow;

    update_team_color_from_names();
}

void RefereeBase::set_team_color(bool is_blue) {
    has_any_info_ = true;
    blue_team_ = is_blue;
}

void RefereeBase::override_goalie(uint8_t goalie_id) {
    if (blue_team_) {
        blue_info_.goalie = goalie_id;
    } else {
        yellow_info_.goalie = goalie_id;
    }
}

static PlayState resolve_play_state(const PlayState& yellow_vision_centric_play_state,
                                    bool blue_team, bool defend_plus_x,
                                    const FieldDimensions& dimensions) {
    return yellow_vision_centric_play_state.opposite_team(blue_team).with_transform(
        rj_common::world_to_team(dimensions, defend_plus_x));
}

void RefereeBase::send() {
    if (!has_any_info_ || !has_game_settings_ || !has_field_dimensions_) {
        return;
    }

    GoalieMsg goalie_msg;
    goalie_msg.goalie_id = blue_team_ ? blue_info_.goalie : yellow_info_.goalie;
    goalie_id_pub_->publish(goalie_msg);

    const auto resolved_play_state =
        resolve_play_state(yellow_play_state_, blue_team_, game_settings_.defend_plus_x, [&] {
            FieldDimensions field_dimensions;
            rclcpp::TypeAdapter<FieldDimensions, FieldDimensions::Msg>::convert_to_custom(
                field_dimensions_, field_dimensions);
            return field_dimensions;
        }());
    PlayState::Msg play_state_msg;
    rclcpp::TypeAdapter<PlayState, PlayState::Msg>::convert_to_ros_message(resolved_play_state,
                                                                           play_state_msg);
    play_state_pub_->publish(play_state_msg);

    MatchState::Msg match_state_msg;
    rclcpp::TypeAdapter<MatchState, MatchState::Msg>::convert_to_ros_message(match_state_,
                                                                             match_state_msg);
    match_state_pub_->publish(match_state_msg);

    auto our_info = blue_team_ ? blue_info_ : yellow_info_;
    auto their_info = blue_team_ ? yellow_info_ : blue_info_;
    TeamInfo::Msg our_info_msg;
    TeamInfo::Msg their_info_msg;
    rclcpp::TypeAdapter<TeamInfo, TeamInfo::Msg>::convert_to_ros_message(our_info, our_info_msg);
    rclcpp::TypeAdapter<TeamInfo, TeamInfo::Msg>::convert_to_ros_message(their_info,
                                                                         their_info_msg);
    our_team_info_pub_->publish(our_info_msg);
    their_team_info_pub_->publish(their_info_msg);

    TeamColorMsg team_color;
    team_color.is_blue = blue_team_;
    team_color_pub_->publish(team_color);
}

void RefereeBase::update_team_color_from_names() {
    if (our_name_.empty() || blue_info_.name == yellow_info_.name) {
        return;
    }

    if (our_name_ == blue_info_.name) {
        set_team_color(true);
    } else if (our_name_ == yellow_info_.name) {
        set_team_color(false);
    }
}

}  // namespace referee

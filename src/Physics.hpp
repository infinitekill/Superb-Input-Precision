#pragma once

#include "Prelude.hpp"
#include <optional>

// recreations of parts of PlayerObject's y physics that take the velocity to work on
// so they can run on subtick velocities without modifying said PlayerObject

// also some sip helpers built on them
namespace subtickinputs::physics {

	// Predicted gamemode overlay used for the remainder of a tick after a mode portal.
	// The live PlayerObject is not mutated during prediction.
	struct PredictedMode {
		bool ship = false;
		bool bird = false;
		bool ball = false;
		bool robot = false;
		bool spider = false;
		bool dart = false;
		bool swing = false;
		// PlayerObject::togglePlayerScale writes m_vehicleSize directly: 1.0 normal, 0.6 mini.
		float vehicleSize = 1.0f;

		static PredictedMode fromPlayer(PlayerObject* player) {
			PredictedMode mode;
			mode.ship = player->m_isShip;
			mode.bird = player->m_isBird;
			mode.ball = player->m_isBall;
			mode.robot = player->m_isRobot;
			mode.spider = player->m_isSpider;
			mode.dart = player->m_isDart;
			mode.swing = player->m_isSwing;
			mode.vehicleSize = player->m_vehicleSize;
			return mode;
		}
		bool isFlying() const { return ship || bird || dart || swing; }
		bool isBasic() const { return !isFlying() && !ball && !spider; }
	};

	// the rounding from setYVelocity
	double roundVelocity(double value);

	// the yvel redirectPlayerForce sets, given the yvel from before the redirect
	double getRedirectedYVelocity(
		PlayerObject* player, double yVel, float rotation, float modifier, float minimum, float maximum);

	// the yvel updateJump sets for a swing click, given the yvel from before the click
	double getSwingJumpYVelocity(double yVel);

	// the yvel updateJump sets for a ufo click (including the upward speed kept from a slope),
	// given the yvel from before the click
	double getUfoJumpYVelocity(PlayerObject* player, double yVel);

	// the yvel after scaledDt worth (could be a fraction of a tick) of what PlayerObject::update does,
	// given the player's current state (does not cover platformer)
	// subtick velocities are never rounded, regardless of velocity unrounding settings
	double advanceYVelocity(PlayerObject* player, double yVel, float scaledDt, bool isSubtickVelocity,
		std::optional<bool> upsideDownOverride = std::nullopt, PredictedMode const* modeOverride = nullptr);

	// the x displacement after physicsDt worth of what PlayerObject::update does.
	// platformer uses its signed m_platformerXVelocity directly (without reverseMod/sync)
	double getXDisplacement(PlayerObject* player, float physicsDt);

	// Predictive port of the platformer X acceleration/deceleration part of
	// PlayerObject::updateMove. Returns velocity after scaledDt without mutating player.
	double advancePlatformerXVelocity(PlayerObject* player, double xVel, float scaledDt,
		PredictedMode const* modeOverride = nullptr);

	// Per-tick predicted horizontal state. Some updateMove branches accumulate
	// across multiple predicted input segments, so callers can carry this struct.
	struct PlatformerXState {
		double xVel = 0.0;
		double slopeSpeedBonus = 0.0;
		bool isSliding = false;
		bool lastSlideLeft = false;
		bool affectedByForces = false;
		float decelerationRamp = 0.0f;
		bool hasPredictedSlope = false;
		float predictedSlopeAngleRadians = 0.0f;

		static PlatformerXState fromPlayer(PlayerObject* player);
	};
	double advancePlatformerXVelocity(PlayerObject* player, PlatformerXState& state, float scaledDt,
		PredictedMode const* modeOverride = nullptr);

	// the y displacement after scaledDt worth (ideally NOT a fraction) of what PlayerObject::update does,
	// given the player's current state
	// does NOT account for like collisions and stuff as those happen after PlayerObject::update
	double getYDisplacement(PlayerObject* player, float scaledDt, float physicsDt,
		std::optional<bool> upsideDownOverride = std::nullopt, PredictedMode const* modeOverride = nullptr);

	// the position along the axis that update applies the y displacement to
	float getMovementAxisPos(PlayerObject* player);

} // namespace subtickinputs::physics

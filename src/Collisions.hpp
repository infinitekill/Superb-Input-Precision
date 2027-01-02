#pragma once

#include <optional>

#include "Physics.hpp"
#include "Prelude.hpp"

// read-only recreations of the y parts of GJBaseGameLayer::checkCollisions,
// so sip can tell where a tick's movement would end up after collisions without running them
namespace subtickinputs::collisions {

	#ifdef GEODE_IS_WINDOWS
	// effective predicted world-space object delta for this tick
	std::optional<CCPoint> getPredictedObjectDelta(
		GJEffectManager* manager, GJBaseGameLayer* layer, GameObject* object, float physicsDt);
	#endif

	// Predicted player flags after a state-changing collision within the current tick.
	struct PredictedPlayerFlags {
		bool isJumping = false;
		bool onGround = true;
		bool holdingJump = false;
		bool canJump = true;
	};

	struct CollisionPrediction {
		double yDisplacement = 0.0;
		// platformer horizontal correction: collision against a wall can stop X movement
		// before the ordinary constant-velocity X displacement reaches its endpoint.
		double xDisplacement = 0.0;
		std::optional<double> platformerXVelocity;
		bool platformerXVelocityChanged = false;
		// set when a slope landing invoked hitGround (or its post-hit slope velocity rule)
		std::optional<double> slopeYVelocity;
		// set when the post-collision ground-velocity boost transition changes m_yVelocity
		std::optional<double> groundBoostYVelocity;
		// hitGround state, for callers that need to reason about the predicted contact
		bool slopeOnGround = false;
		bool slopeIsOnGround = false;
		bool slopeGroundedSinceLastFlip = false;
		bool slopeSafeGraze = false;
		bool slopePushUp = false;
		bool slopeHitGround = false;
		bool slopeFlying = false;
		std::optional<double> slopeVelocity;
		bool slopeContact = false;
		// persistent state for next-tick collidedWithSlopeInternal priority/velocity rules
		int slopeID = 0;
		float slopeAngle = 0.0f;
		bool slopeFloorTop = false;
		bool slopeUphill = false;
		bool slopeWasOn = false;
		bool slopeOn = false;
		double slopeLastYVelocity = 0.0;
		double slopeGroundYVelocity = 0.0;
		CCPoint slopeTickDelta;
		// [slope rotation] collidedWithSlopeInternal's new target m_slopeRotation, in radians.
		// this is consumed by the next tick's playerFeet/cos(m_slopeRotation) early return.
		bool hasSlopeRotation = false;
		float slopeRotationTarget = 0.0f;
		// [slope damage outcome] what the native wrong-side/head-hit path would do.
		// these are outcomes only; the actual live mutation still belongs to Geometry Dash.
		bool slopeWouldDestroy = false;
		bool slopeWouldDamage = false;
		bool slopeDamageIgnored = false;
		// [F-block prediction] didHitHead/hardFlipGravity applied inside the ordered block loop.
		std::optional<double> blockFlipYVelocity;
		bool predictedGravityFlipped = false;
		bool predictedUpsideDown = false;
		bool blockDidHitHead = false;
		bool blockIsJumping = false;
		bool blockOnGround = false;
		bool blockCanJumpCleared = false;
		bool blockJumpFlagsCleared = false;
		// [non-solid effect outcomes] record what the engine's collision dispatch
		// would see without activating/mutating the live object.
		bool blockTouchedHazard = false;
		int blockHazardID = 0;
		bool blockActivatedEffectIgnored = false;
		bool blockUnsupportedEffect = false;
		int blockUnsupportedEffectID = 0;
		int blockUnsupportedEffectType = 0;
		bool blockHazardWouldDestroy = false;
		bool blockHazardWouldDamage = false;
		bool blockHazardDamageIgnored = false;
		// second consecutive out-of-bounds tick kills the player; outcome only, no live mutation
		bool outOfBoundsWouldDestroy = false;
		// [ring/pad prediction] velocity/gravity effects applied by common jump pads.
		bool effectVelocitySet = false;
		double effectYVelocity = 0.0;
		bool effectGravityFlip = false;
		bool effectUpsideDown = false;
		bool effectJumpStarted = false;
		bool effectOnGround = false;
		bool effectCanJumpCleared = false;
		int effectObjectID = 0;
		// [mode portal prediction] predicted gamemode for the remainder of this tick.
		bool effectModeChanged = false;
		physics::PredictedMode effectMode;
		// [dash-ring prediction] startDashing's persistent predicted state.
		bool effectDashActive = false;
		double effectDashX = 0.0;
		double effectDashY = 0.0;
		double effectDashAngle = 0.0;
		double effectDashStartTime = 0.0;
		int effectDashRingID = 0;
		// [teleport effects] predicted destination from getPortalTargetPos. The live player is
		// not moved here; the input predictor can consume this position for the same tick.
		bool effectTeleport = false;
		double effectTeleportX = 0.0;
		double effectTeleportY = 0.0;
		int effectTeleportObjectID = 0;
		// [moving-block response] post-collision Y velocity from the solid-block pass.
		// Unlike special-effect velocities, this is the velocity vanilla writes while
		// resolving a moving block hit/snap and must feed into corrected velocity.
		std::optional<double> postCollisionYVelocity;
		// Last solid block that snapped the player this tick, for input carry adjustment.
		GameObject* blockTouched = nullptr;
	};

	// what the net y displacement would be after collisions, given a proposed yDisp from the start of the tick
	// nullopt for a tick it can't predict yet
	std::optional<CollisionPrediction> getCollidedYDisplacement(
		PlayerObject* player, double yDisp, float scaledDt, float elapsedPhysicsDt, float tickPhysicsDt,
		std::optional<double> platformerXDisplacement = std::nullopt,
		std::optional<bool> upsideDownOverride = std::nullopt,
		PredictedPlayerFlags const* predictedFlags = nullptr,
		physics::PredictedMode const* predictedMode = nullptr,
		std::optional<double> predictedYVelocity = std::nullopt);
	void setDiagnosticInputIsPress(bool isPress);

} // namespace subtickinputs::collisions

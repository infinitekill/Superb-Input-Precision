#pragma once

#include <optional>

#include "Prelude.hpp"

// read-only recreations of the y parts of GJBaseGameLayer::checkCollisions,
// so sip can tell where a tick's movement would end up after collisions without running them
namespace subtickinputs::collisions {

	struct CollisionPrediction {
		double yDisplacement = 0.0;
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
	};

	// what the net y displacement would be after collisions, given a proposed yDisp from the start of the tick
	// nullopt for a tick it can't predict yet
	std::optional<CollisionPrediction> getCollidedYDisplacement(
		PlayerObject* player, double yDisp, float scaledDt, float elapsedPhysicsDt, float tickPhysicsDt);
	void setDiagnosticInputIsPress(bool isPress);

} // namespace subtickinputs::collisions

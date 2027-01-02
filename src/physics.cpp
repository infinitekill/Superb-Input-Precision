#include "Physics.hpp"

#include <algorithm>
#include <cmath>

#include "Config.hpp"

using namespace subtickinputs;

// atp i might as well make a new PlayerObject 🫩
namespace subtickinputs::physics {

	// recreations of vanilla functions, for a given velocity

	// [F-block prediction] use a predicted gravity orientation instead of the live object's
	// orientation for the remainder of a tick in which a flip block changed gravity.
	static bool isUpsideDownForPrediction(PlayerObject* player, std::optional<bool> upsideDownOverride) {
		return upsideDownOverride.value_or(player->m_isUpsideDown);
	}

	static int flipModForPrediction(PlayerObject* player, std::optional<bool> upsideDownOverride) {
		return isUpsideDownForPrediction(player, upsideDownOverride) ? -1 : 1;
	}

	static bool predShip(PlayerObject* p, PredictedMode const* m) { return m ? m->ship : p->m_isShip; }
	static bool predBird(PlayerObject* p, PredictedMode const* m) { return m ? m->bird : p->m_isBird; }
	static bool predBall(PlayerObject* p, PredictedMode const* m) { return m ? m->ball : p->m_isBall; }
	static bool predRobot(PlayerObject* p, PredictedMode const* m) { return m ? m->robot : p->m_isRobot; }
	static bool predSpider(PlayerObject* p, PredictedMode const* m) { return m ? m->spider : p->m_isSpider; }
	static bool predDart(PlayerObject* p, PredictedMode const* m) { return m ? m->dart : p->m_isDart; }
	static bool predSwing(PlayerObject* p, PredictedMode const* m) { return m ? m->swing : p->m_isSwing; }
	static bool predFlying(PlayerObject* p, PredictedMode const* m) {
		return m ? m->isFlying() : p->isFlying();
	}
	static bool predBasic(PlayerObject* p, PredictedMode const* m) {
		return m ? m->isBasic() : p->isInBasicMode();
	}
	static float predVehicleSize(PlayerObject* p, PredictedMode const* m) {
		return m ? m->vehicleSize : p->m_vehicleSize;
	}
	static bool predMini(PlayerObject* p, PredictedMode const* m) {
		return predVehicleSize(p, m) != 1.0f;
	}

	// PlayerObject::setYVelocity
	double roundVelocity(double value) {
		if (config::velocityUnroundingEnabled) {
			return value;
		}

		int integerPart = static_cast<int>(value);
		return (std::round((value - integerPart) * 1000.0) / 1000.0) + integerPart;
	}

	// PlayerObject::playerIsFalling
	static bool isYVelocityFalling(
		PlayerObject* player, double yVel, float threshold, std::optional<bool> upsideDownOverride) {
		return yVel * flipModForPrediction(player, upsideDownOverride) < threshold;
	}

	// PlayerObject::playerIsFallingBugged
	static bool isYVelocityFallingBugged(
		PlayerObject* player, double yVel, std::optional<bool> upsideDownOverride,
		PredictedMode const* modeOverride = nullptr) {
		if (player->m_isSideways || player->m_isPlatformer || predSwing(player, modeOverride) || player->m_fixGravityBug) {
			return isYVelocityFalling(
				player, yVel, static_cast<float>(player->m_gravity + player->m_gravity), upsideDownOverride);
		}

		// legacy version, this was the "playerIsFalling" of pre-2.2
		// [2.2091 formula fix] dual mode negates the threshold before the upside-down check
		double gravity = player->m_unkA99 ? -player->m_gravity : player->m_gravity;
		double threshold = gravity + gravity;
		return isUpsideDownForPrediction(player, upsideDownOverride) ? yVel > threshold : yVel < threshold;
	}

	// PlayerObject::redirectPlayerForce
	double getRedirectedYVelocity(
		PlayerObject* player, double yVel, float rotation, float modifier, float minimum, float maximum) {
		float xVelFloat = static_cast<float>(player->m_platformerXVelocity);
		float yVelFloat = static_cast<float>(yVel);
		CCPoint force(xVelFloat, yVelFloat);

		float radians = rotation * 0.017453292f;
		float turn = GJBaseGameLayer::convertToClosestDirection(radians - std::atan2(force.y, force.x), 3.1415927f);
		if (turn != 0.0f) {
			float turnCos = std::cos(turn);
			float turnSin = std::sin(turn);
			force = CCPoint((turnCos * force.x) - (turnSin * force.y), (turnCos * force.y) + (turnSin * force.x));
		}
		force *= modifier;

		float length = std::sqrt((force.y * force.y) + (force.x * force.x));
		if (maximum > 0.0f && length > maximum) {
			force *= maximum / length;
		} else if (minimum > 0.0f && minimum > length) {
			if (length != 0.0f) {
				force *= minimum / length;
			} else {
				force = CCPoint(std::cos(radians) * minimum, std::sin(radians) * minimum);
			}
		}

		return player->m_isSideways ? force.x : force.y;
	}

	// pieces of PlayerObject::update and updateJump

	// orbs and pads like red and black uncap the speed (m_isAccelerating) until it's back in range
	// which updateJump checks at its start, before gravity
	// the flag alone only gives info about what is currently in m_yVelocity
	static bool isYVelocityUncapped(
		PlayerObject* player, double yVel, std::optional<bool> upsideDownOverride,
		PredictedMode const* modeOverride = nullptr) {
		if (!player->m_isAccelerating) return false;

		float sizeScale = predMini(player, modeOverride) ? 0.85f : 1.0f;
		double riseLimit = 8.0f / sizeScale;
		double fallLimit = -6.4f / sizeScale;

		double uprightYVel = yVel * flipModForPrediction(player, upsideDownOverride);
		bool backInRange = uprightYVel > fallLimit && uprightYVel < riseLimit;

		return !backInRange;
	}

	// the gravity from updateJump, yVel is the velocity updateJump starts with
	static float getGravityDelta(
		PlayerObject* player, double yVel, float scaledDt, std::optional<bool> upsideDownOverride,
		PredictedMode const* modeOverride = nullptr) {
		if (predRobot(player, modeOverride) && player->m_isRising && player->m_jumpBuffered && !player->m_touchedPad &&
			player->m_accelerationOrSpeed < 1.5f) {
			return 0.0f;
		}

		bool jumpBuffered = player->m_jumpBuffered;
		bool fallingBugged = isYVelocityFallingBugged(player, yVel, upsideDownOverride, modeOverride);
		bool isMini = predMini(player, modeOverride);

		float rawBaseGravity = predBasic(player, modeOverride) ? static_cast<float>(player->m_gravity) : 0.958199f;
		float baseGravity = rawBaseGravity * player->m_gravityMod;
		float sizeFactor = 1.0f;
		if (isMini) sizeFactor = predFlying(player, modeOverride) ? 0.85f : 0.8f;

		float gravPerTick;

		if (predShip(player, modeOverride)) {
			bool isFalling = isYVelocityFalling(player, yVel, 0.0f, upsideDownOverride);
			bool forceNegative = isYVelocityUncapped(player, yVel, upsideDownOverride, modeOverride) ? isFalling : jumpBuffered;

			float shipYVelFactor = 0.8f;
			if (forceNegative) shipYVelFactor = -1.0f;
			if (!jumpBuffered && !fallingBugged) shipYVelFactor = 1.2f;

			if (player->m_isPlatformer) baseGravity *= 0.8f;

			float effectiveBaseGrav = shipYVelFactor >= 0.0f ? baseGravity : rawBaseGravity;
			float gravCoeff = (jumpBuffered && fallingBugged) ? 0.5f : 0.4f;

			gravPerTick = scaledDt * effectiveBaseGrav * shipYVelFactor * gravCoeff / sizeFactor;
		} else if (predBird(player, modeOverride)) {
			float ufoYVelFactor = fallingBugged ? 0.8f : 1.2f;
			gravPerTick = scaledDt * baseGravity * ufoYVelFactor * 0.5f / sizeFactor;
		} else if (predSwing(player, modeOverride)) {
			float swingSizeFactor = isMini ? 0.6f : 0.4f;
			gravPerTick = scaledDt * baseGravity * swingSizeFactor;
		} else {
			float gravCoeff = 1.0f;
			if (predBall(player, modeOverride) || predSpider(player, modeOverride))
				gravCoeff = 0.6f;
			else if (predRobot(player, modeOverride))
				gravCoeff = 0.9f;

			gravPerTick = scaledDt * baseGravity * gravCoeff;
		}

		return flipModForPrediction(player, upsideDownOverride) * gravPerTick;
	}

	// the speed caps updateJump applies right after gravity
	// vanilla mirrors each cap when upside down, done here by capping the velocity as if it were upright
	static double applyYVelocityCaps(
		PlayerObject* player, double preGravityYVel, double yVel, std::optional<bool> upsideDownOverride,
		PredictedMode const* modeOverride = nullptr) {
		int flipMod = flipModForPrediction(player, upsideDownOverride);
		double uprightYVel = yVel * flipMod;

		if (!predFlying(player, modeOverride)) {
			// the jump branch (m_isRising) has no cap, only falling does
			if (player->m_isRising) return yVel;
			return std::max(uprightYVel, -15.0) * flipMod;
		}

		// gd checks if the velocity *before gravity* is already uncapped
		if (isYVelocityUncapped(player, preGravityYVel, upsideDownOverride, modeOverride)) return yVel;

		bool usesMiniScale = predMini(player, modeOverride) && !predSwing(player, modeOverride);
		float sizeScale = usesMiniScale ? 0.85f : 1.0f;
		float modeScale = predSwing(player, modeOverride) ? 1.0f : 0.8f;

		double fallCap = modeScale * -8.0f / sizeScale;
		double riseCap = 8.0f / sizeScale;
		return std::clamp(uprightYVel, fallCap, riseCap) * flipMod;
	}

	// the y velocity added by force blocks in PlayerObject::update
	static double getStateForceDelta(PlayerObject* player, float scaledDt, PredictedMode const* modeOverride = nullptr) {
		if (player->m_stateForce <= 0) return 0.0;

		float modeForceScale = 1.0f;
		if (predShip(player, modeOverride)) {
			modeForceScale = 0.47f;
		} else if (predBird(player, modeOverride)) {
			modeForceScale = 0.58f;
		} else if (predSwing(player, modeOverride)) {
			modeForceScale = 0.4f;
		} else if (predBall(player, modeOverride) || predSpider(player, modeOverride)) {
			modeForceScale = 0.6f;
		} else if (predRobot(player, modeOverride)) {
			modeForceScale = 0.9f;
		}

		if (predMini(player, modeOverride)) {
			if (predShip(player, modeOverride)) {
				modeForceScale = 0.5875f;
			} else if (predBird(player, modeOverride)) {
				modeForceScale = 0.72499996f;
			} else if (predSwing(player, modeOverride)) {
				modeForceScale = 0.61538464f;
			}
		}

		return static_cast<double>(scaledDt * player->m_stateForceVector.y * modeForceScale);
	}

	double getSwingJumpYVelocity(double yVel) {
		return static_cast<float>(yVel) * 0.8f;
	}

	double getUfoJumpYVelocity(PlayerObject* player, double yVel) {
		float jumpSpeed = player->m_vehicleSize != 1.0f ? (8.0f * 0.85f) : 7.0f;
		int flipMod = player->flipMod();
		if (yVel * flipMod >= jumpSpeed) return yVel;

		double jumpYVel = jumpSpeed * flipMod;

		// jumping while going up a slope keeps some of the slope's upward speed (capped at 1.4x the jump)
		// cube, ball, and robot do this too, but their jumps always overwrite so only ufo needs it recreated
		// unlike the jump itself, vanilla doesn't flip the slope speed or its cap when upside down
		if ((player->m_isOnSlope || player->m_wasOnSlope) && player->m_slopeVelocity > 0.0f) {
			double slopeJumpCap = static_cast<float>(jumpYVel * 1.4);
			return std::min(jumpYVel + (player->m_slopeVelocity * 0.5f), slopeJumpCap);
		}

		return jumpYVel;
	}

	// the yvel updateJump sets for wave on every tick, which ignores the previous yvel
	// this would probably break if the player is somehow in platformer while in wave
	// but that's lowk on you if you doing that 😂
	static double getWaveYVelocity(PlayerObject* player) {
		int bufferMod = player->m_jumpBuffered ? 1 : -1;
		return player->getCurrentXVelocity() * player->flipMod() * bufferMod;
	}

	// sip helpers

	double advanceYVelocity(PlayerObject* player, double yVel, float scaledDt, bool isSubtickVelocity,
		std::optional<bool> upsideDownOverride, PredictedMode const* modeOverride) {
		if (player->m_isDead || player->m_isLocked) return yVel;

		// clang-format off
		auto roundIfNeeded = [isSubtickVelocity](double value) {
			return isSubtickVelocity ? value : roundVelocity(value);
		};
		// clang-format on

		if (predDart(player, modeOverride)) {
			yVel = roundIfNeeded(getWaveYVelocity(player));
		} else {
			double preGravityYVel = yVel;
			yVel = roundIfNeeded(yVel - getGravityDelta(player, preGravityYVel, scaledDt, upsideDownOverride, modeOverride));
			yVel = roundIfNeeded(applyYVelocityCaps(player, preGravityYVel, yVel, upsideDownOverride, modeOverride));
		}

		yVel = roundIfNeeded(yVel + getStateForceDelta(player, scaledDt, modeOverride));

		// vanilla zeroes velocity in every tick spent dashing, so no time passing (scaledDt == 0) means nothing zeroed
		// this also keeps compatibility with like dash swift clicks
		if (player->m_isDashing && scaledDt > 0.0f) {
			// PlayerObject::update zeroes dashing Y velocity, then platformer writes m_dashY back.
			yVel = player->m_isPlatformer ? player->m_dashY : 0.0;
		}

		return yVel;
	}

	// PlayerObject::updateMove (RVA 0x4e8310), platformer horizontal movement.
	// The animation/turn effects are omitted; the numeric velocity evolution uses the
	// recovered constants: dt * 0.5 acceleration, *1.5 direction reversal, *0.2 on ice,
	// and *0.05 exponential deceleration without directional input.
	PlatformerXState PlatformerXState::fromPlayer(PlayerObject* player) {
		return PlatformerXState{
			.xVel = player->m_platformerXVelocity,
			.slopeSpeedBonus = player->m_slopeSpeedBonus,
			.isSliding = player->m_isSliding,
			.lastSlideLeft = player->m_lastSlideLeft,
			.affectedByForces = player->m_affectedByForces,
			.decelerationRamp = player->m_decelerationRamp,
			.hasPredictedSlope = player->m_currentSlope != nullptr,
			.predictedSlopeAngleRadians = player->m_slopeAngleRadians,
		};
	}

	double advancePlatformerXVelocity(PlayerObject* player, PlatformerXState& state, float scaledDt,
		PredictedMode const* modeOverride) {
		if (player->m_isDead || player->m_isLocked || scaledDt <= 0.0f) return state.xVel;
		double xVel = state.xVel;

		const double baseMaxSpeed =
			static_cast<double>(player->m_playerSpeed) * player->m_speedMultiplier;
		const bool onIce = player->m_isOnIce;
		double scale = onIce ? 0.2 : 1.0;

		bool left = player->m_holdingLeft;
		bool right = player->m_holdingRight;
		if (left && right) {
			// updateMove resolves both directions using m_leftPressedFirst.
			if (player->m_leftPressedFirst) right = false;
			else left = false;
		}

		bool forcedLeft = player->m_forcedSlideLeft;
		bool forcedRight = player->m_forcedSlideRight;
		bool hasForced = forcedLeft || forcedRight;
		bool hasDirection = left || right || hasForced;
		bool slopeBoostCandidate =
			((forcedLeft && left) || (forcedRight && right)) &&
			std::abs(xVel) >= baseMaxSpeed * 0.95 && player->m_isOnSlope &&
			!player->m_slopeResnapped;
		double maxSpeed = baseMaxSpeed;
		if (state.isSliding || slopeBoostCandidate) {
			// updateMove applies the accumulated slope speed bonus to the target speed.
			double slopeFactor = 1.0;
			if (player->m_slopeAngle < 0.0f) {
				slopeFactor = 1.0 - (static_cast<double>(player->m_slopeAngle) / 15.0) * 0.3;
			}
			if (slopeBoostCandidate) {
				state.slopeSpeedBonus += static_cast<double>(scaledDt) * 0.25 * slopeFactor;
			}
			maxSpeed += state.slopeSpeedBonus;
			state.isSliding = true;
		}

		// updateMove's airborne direction-change ramp. It multiplies the same
		// acceleration factor used by directional input.
		if (!onIce && !player->m_touchingGround && left != state.lastSlideLeft) {
			if (player->m_slopeJumpCount < 1) {
				const double sinceJump = player->m_totalTime - player->m_slopeJumpResetTime;
				if (sinceJump < 0.5) {
					scale = 0.2 + sinceJump * 1.6;
				}
			} else {
				scale = 0.2;
			}
		}
		if (forcedLeft) state.lastSlideLeft = true;
		else if (forcedRight) state.lastSlideLeft = false;

		// Forced-slide acceleration block in updateMove. Slope angle in radians is
		// converted to degrees and clamped to [40, 80]; the resulting normalized
		// ramp drives the per-substep forced-slide acceleration.
		if (hasForced) {
			const double angleDeg = (state.hasPredictedSlope || player->m_currentSlope)
				? std::abs(static_cast<double>(state.hasPredictedSlope
					? state.predictedSlopeAngleRadians : player->m_slopeAngleRadians) * 57.29578)
				: 0.0;
			const double clampedAngle = std::min(std::max(angleDeg, 40.0), 80.0);
			const double normalized = (clampedAngle - 40.0) / 40.0;
			double forcedStep = static_cast<double>(scaledDt) * 0.5 *
				(normalized * 0.5 + 0.5) * 0.4;
			if (predShip(player, modeOverride)) forcedStep *= 0.7;
			double ramp = normalized;
			const bool forcedOpposes = (forcedLeft && xVel > 0.0) ||
				(forcedRight && xVel <= 0.0 && xVel != 0.0);
			if (forcedOpposes) {
				if (predShip(player, modeOverride)) ramp += -0.25;
				else if (predBall(player, modeOverride)) ramp += -0.28;
				else if (predSpider(player, modeOverride)) ramp += -0.2;
				if (onIce) ramp *= 4.0;
				if ((forcedLeft && right) || (forcedRight && left)) ramp *= 0.8;
				ramp *= static_cast<double>(scaledDt) * 0.5;
				if (forcedStep < ramp) forcedStep = ramp;
			} else if ((forcedLeft && right) || (forcedRight && left)) {
				forcedStep += static_cast<double>(scaledDt) * 0.5;
			}
			// updateMove applies an extra damping before adding the forced-slide step.
			if ((state.hasPredictedSlope || player->m_isOnSlope) && !player->m_wasTouchingGround &&
				player->m_slopeJumpCount > 0 && !player->m_slopeResnapped) {
				xVel *= 0.8;
			}
			xVel += (forcedLeft ? -1.0 : 1.0) * forcedStep;
		}

		// updateMove builds m_decelerationRamp only while there is no held/forced
		// direction. The decay coefficient then comes from momentum/slide state.
		const bool decelScaleMoving = onIce || player->m_isMoving;
		const double decelScale = decelScaleMoving ? 0.2 : 1.0;
		double decelCoefficient = 0.05;
		if (hasDirection) {
			state.decelerationRamp = 0.0f;
		} else if (!onIce) {
			float rampRate = 0.2f;
			if (!player->m_touchingGround) {
				if (!predShip(player, modeOverride) && !predBall(player, modeOverride) && !predBird(player, modeOverride)) {
					rampRate = (!predRobot(player, modeOverride) && !predSpider(player, modeOverride)) ? 0.05f : 0.1f;
				} else {
					rampRate = 0.02f;
				}
			}
			decelCoefficient = std::min(state.decelerationRamp + rampRate, 1.0f);
			state.decelerationRamp += scaledDt * rampRate;
		} else {
			decelCoefficient = 0.2;
		}
		if (onIce || (!player->m_hasPlatformMomentum && !state.affectedByForces && !player->m_isMoving)) {
			if (!onIce && player->m_forcedSlopeSlide) decelCoefficient = 0.1;
		} else {
			decelCoefficient = 0.05;
			if (!player->m_decreaseBoostSlide && !hasDirection) decelCoefficient = 0.2;
		}
		auto decay = [&](double velocity) {
			return velocity - velocity * decelCoefficient * scaledDt * decelScale;
		};

		if (!hasDirection) {
			xVel = decay(xVel);
			state.xVel = xVel;
			if (std::abs(xVel) < 0.5) state.affectedByForces = false;
			return state.xVel;
		}

		// Holding input takes priority; forced-slide flags supply the same direction
		// when no physical held direction is present.
		bool movingLeft = left || right ? left : forcedLeft;
		int direction = movingLeft ? -1 : 1;
		double acceleration = scaledDt * 0.5 * scale;
		if ((direction < 0 && xVel > 0.0) || (direction > 0 && xVel < 0.0)) {
			acceleration *= 1.5;
		}

		if (direction < 0) {
			if (xVel > -maxSpeed) {
				xVel -= acceleration;
				if (xVel < -maxSpeed) xVel = -maxSpeed;
			} else {
				xVel = decay(xVel);
			}
		} else {
			if (xVel < maxSpeed) {
				xVel += acceleration;
				if (xVel > maxSpeed) xVel = maxSpeed;
			} else {
				xVel = decay(xVel);
			}
		}

		if (std::abs(xVel) < 0.5) state.affectedByForces = false;
		state.xVel = xVel;
		return state.xVel;
	}

	double advancePlatformerXVelocity(PlayerObject* player, double xVel, float scaledDt,
		PredictedMode const* modeOverride) {
		PlatformerXState state = PlatformerXState::fromPlayer(player);
		state.xVel = xVel;
		return advancePlatformerXVelocity(player, state, scaledDt, modeOverride);
	}

	double getXDisplacement(PlayerObject* player, float physicsDt) {
		if (player->m_isDead || player->m_isLocked) return 0.0;

		// PlayerObject::getCurrentXVelocity returns the signed m_platformerXVelocity
		// directly in platformer mode. Its direction is already part of the velocity,
		// so the non-platformer reverseMod/reverseSync adjustment must not be applied.
		if (player->m_isPlatformer) {
			// PlayerObject::update replaces platformerXVelocity with m_dashX while dashing,
			// and advances X by m_dashX * dt. Use the persisted dash component directly.
			if (player->m_isDashing) return player->m_dashX * physicsDt;
			return player->m_platformerXVelocity * physicsDt;
		}

		double xOffset = player->getCurrentXVelocity() * physicsDt;
		return (xOffset * player->reverseMod()) + player->m_reverseSyncStep;
	}

	double getYDisplacement(PlayerObject* player, float scaledDt, float physicsDt,
		std::optional<bool> upsideDownOverride, PredictedMode const* modeOverride) {
		if (player->m_isDead || player->m_isLocked) return 0.0;

		double xOffset = player->getCurrentXVelocity() * physicsDt;

		if (player->m_isDashing) {
			double dashStep = player->m_isPlatformer ? scaledDt : xOffset;
			return player->m_dashY * dashStep;
		}

		if (predDart(player, modeOverride)) {
			int bufferMod = player->m_jumpBuffered ? 1 : -1;
			double yOffset = std::abs(xOffset) * flipModForPrediction(player, upsideDownOverride) * bufferMod;
			return predMini(player, modeOverride) ? yOffset * 2.0 : yOffset;
		}

		return advanceYVelocity(player, player->m_yVelocity, scaledDt, false, upsideDownOverride, modeOverride) * scaledDt;
	}

	float getMovementAxisPos(PlayerObject* player) {
		return player->m_isSideways ? player->getPositionX() : player->getPositionY();
	}

} // namespace subtickinputs::physics

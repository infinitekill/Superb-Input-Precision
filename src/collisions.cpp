#include "Collisions.hpp"

#include <Geode/modify/GJBaseGameLayer.hpp>
#include <array>
#include <cmath>
#include <cstring>
#include <optional>

#include "Config.hpp"
#include "Physics.hpp"
#include "SIPlayerObject.hpp"

using namespace subtickinputs;

namespace subtickinputs::collisions {
	// These two GameObject methods are not exported by the iOS build. The iOS
	// predictor takes the conservative path (no extended slope prediction), so
	// these stubs are only there to keep the shared source linkable.
	static float portableGetSlopeAngle(GameObject* object) {
#ifdef GEODE_IS_IOS
		(void)object;
		return 0.0f;
#else
		return object->getSlopeAngle();
#endif
	}
	static bool portableSlopeFloorTop(GameObject* object) {
#ifdef GEODE_IS_IOS
		(void)object;
		return false;
#else
		return object->slopeFloorTop();
#endif
	}
	static bool g_diagnosticInputIsPress = true;
	// A mismatch is logged from checkCollisions, after processInputs may already have handled
	// more events. Keep the event kind that produced each player's last prediction separately.
	static bool g_diagnosticPredictionIsPress[2] = {true, true};

	void setDiagnosticInputIsPress(bool isPress) {
		g_diagnosticInputIsPress = isPress;
	}

	// GameObject::getObjectRect, but for a given position
	static CCRect getPlayerRect(PlayerObject* player, const CCPoint& pos) {
		CCSize size = player->getObjectRect().size;
		return CCRect(pos.x - (size.width / 2.0f), pos.y - (size.height / 2.0f), size.width, size.height);
	}

	namespace {
		// the player's state during the solid block collision loop
		struct PlayerBlockCollisionState {
			// m_lastPos is the player's position at the start of the tick, before PlayerObject::update moved it
			// it's only used to tell which side of a block the player came from, so no block changes it
			const CCPoint m_lastPos;
			CCPoint m_pos;
			double m_yVelocity;

			// m_lastSnappedBlock and m_lastSnappedOffsetX are copies of the player's m_objectSnappedTo and m_snapDistance
			GameObject* m_lastSnappedBlock;
			double m_lastSnappedOffsetX;

			bool m_headHitFlippedGravity = false;
		};
	} // namespace

	// PlayerObject::checkSnapJumpToObject, which only moves x (the "nudge") but it can affect the y snapping indirectly
	// note: everything in this file that uses the term "snap" refers to the player's *y* getting snapped to some surface
	// but robtop also decided to add "snap" to this function's name, so oh well 🤷‍♂️
	static void nudgeXToBlock(PlayerObject* player, GameObject* block, PlayerBlockCollisionState& playerState) {
		GameObject* lastSnappedBlock = playerState.m_lastSnappedBlock;

		// the next block's nudge reads these, so they're updated whether or not this one nudged,
		// same as vanilla's m_objectSnappedTo and m_snapDistance
		auto storeSnappedBlock = [&] {
			playerState.m_lastSnappedBlock = block;
			playerState.m_lastSnappedOffsetX = playerState.m_pos.x - block->getPositionX();
		};

		bool canNudge = lastSnappedBlock && lastSnappedBlock->m_uniqueID != block->m_uniqueID &&
			lastSnappedBlock->getType() == GameObjectType::Solid;
		if (!canNudge) {
			storeSnappedBlock();
			return;
		}

		// how many units along x a jump *should* go when it lands one block up, two blocks up, or one block down
		// (according to robtop design choices, the purpose of checkSnapJumpToObject is to actually make this happen)
		float jumpUpOneX = 120.0f;
		float jumpUpTwoX = 90.0f;
		float jumpDownOneX = 150.0f;

		// how far off the block can be from the desired jump distance and still count
		// also the most units the nudge can move the player along x
		float tolerance = 1.0f;

		float speed = player->m_playerSpeed;
		if (speed == 0.7f) {
			jumpUpOneX = 90.0f;
			jumpUpTwoX = 60.0f;
			jumpDownOneX = 120.0f;
		} else if (speed == 1.1f) {
			jumpUpOneX = 150.0f;
			jumpUpTwoX = 120.0f;
			jumpDownOneX = 195.0f;
			tolerance = 2.0f;
		} else if (speed == 1.3f) {
			jumpUpOneX = 180.0f;
			jumpUpTwoX = 135.0f;
			jumpDownOneX = 225.0f;
			tolerance = 2.0f;
		}

		// mini uses a shorter up one distance, but only at 1x, 2x and 3x
		bool isMini = player->m_vehicleSize != 1.0f;
		bool usesMiniJumpUpOneX = isMini && (speed == 0.9f || speed == 1.1f || speed == 1.3f);
		if (usesMiniJumpUpOneX) jumpUpOneX = 90.0f;

		CCPoint lastSnappedPos = lastSnappedBlock->getRealPosition();
		CCPoint blockPos = block->getRealPosition();

		auto blockIsWhereJumpLands = [&](float jumpX, float jumpY) {
			return std::abs(blockPos.x - (lastSnappedPos.x + jumpX)) <= tolerance &&
				std::abs(blockPos.y - (lastSnappedPos.y + jumpY)) <= tolerance;
		};

		int flipMod = player->flipMod();
		bool blockIsUpOne = blockIsWhereJumpLands(jumpUpOneX, flipMod * 30.0f);
		bool blockIsUpTwo = blockIsWhereJumpLands(jumpUpTwoX, flipMod * 60.0f);
		bool blockIsDownOne = blockIsWhereJumpLands(jumpDownOneX, flipMod * -30.0f);

		if (!blockIsUpOne && !blockIsUpTwo && !blockIsDownOne) {
			storeSnappedBlock();
			return;
		}

		double maxNudge = tolerance;

		// the x with the same offset on this block as on the last one
		double alignedX = static_cast<double>(block->getPositionX()) + playerState.m_lastSnappedOffsetX;
		double playerX = playerState.m_pos.x;

		// the ifs are effectively clamping the alignedX to be within maxNudge of playerX
		// but std::clamp relies on playerX and alignedX being close enough that floating point errors don't cause issues
		// plus gd uses this manual clamping
		double nudgedX = alignedX;
		if (alignedX - playerX > maxNudge) {
			nudgedX = playerX + maxNudge;
		} else if (playerX - alignedX > maxNudge) {
			nudgedX = playerX - maxNudge;
		}

		playerState.m_pos.x = static_cast<float>(nudgedX);

		storeSnappedBlock();
	}

	#ifdef GEODE_IS_WINDOWS
	// [moving-slope prediction] same engine-backed normal move-command step used for moving ground.
	static std::optional<CCPoint> predictSlopeTickDelta(GJEffectManager* manager, GameObject* slope, float physicsDt) {
		if (!manager || !slope || !slope->m_groups) return std::nullopt;
		double totalX = 0.0;
		double totalY = 0.0;
		bool found = false;
		for (const auto& command : manager->m_groupCommandVector) {
			if (command.m_finished || command.m_disabled) continue;
			bool targets = false;
			for (int i = 0; i < slope->m_groupCount; ++i) {
				if ((*slope->m_groups)[i] == command.m_targetGroupID) { targets = true; break; }
			}
			if (!targets) continue;
			if (command.m_commandType != 0) return std::nullopt;
			if (command.m_lockToPlayerX || command.m_lockToPlayerY || command.m_lockToCameraX ||
				command.m_lockToCameraY) return std::nullopt;
			static_assert(sizeof(GroupCommandObject2) == 0x208);
			alignas(8) std::array<std::byte, sizeof(GroupCommandObject2)> copy;
			std::memcpy(copy.data(), &command, sizeof(copy));
			using StepFunction = void(__fastcall*)(void*, float);
			auto* step = reinterpret_cast<StepFunction>(
				reinterpret_cast<std::byte*>(geode::base::get()) + 0x361db0);
			step(copy.data(), physicsDt / 60.0f);
			double dx, dy;
			std::memcpy(&dx, copy.data() + 0x40, sizeof(dx));
			std::memcpy(&dy, copy.data() + 0x48, sizeof(dy));
			totalX += dx; totalY += dy; found = true;
		}
		if (!found) return std::nullopt;
		return CCPoint(static_cast<float>(totalX), static_cast<float>(totalY));
	}
	#endif

	static std::optional<CCPoint> getPredictedSlopeDelta(
		PlayerObject* player, GameObject* slope, float physicsDt) {
		if (physicsDt <= 0.0f) return std::nullopt;
		#ifdef GEODE_IS_WINDOWS
		if (auto* layer = player->m_gameLayer) {
			if (auto* manager = layer->m_effectManager) {
				if (auto predicted = predictSlopeTickDelta(manager, slope, physicsDt)) return predicted;
			}
		}
		#else
		(void) player;
		#endif
		CCPoint real = slope->getRealPosition();
		const CCPoint& last = slope->getLastPosition();
		if (real.x == last.x && real.y == last.y) return CCPoint(0.0f, 0.0f);
		return std::nullopt;
	}

	// [slope prediction] a slope approached from its correct-gravity side
	// (case1) by an upright or upside-down Cube/Robot.
	static bool isHoldingJump(PlayerObject* player) {
		// m_jumpBuffered is a different state and can stay set after a release. The verified
		// 2.2091 binding exposes buttonDown(), which reads the actual held-button map.
		return player->buttonDown(PlayerButton::Jump);
	}

	static char const* playerGamemode(PlayerObject* player) {
		if (player->m_isBall) return "ball";
		if (player->m_isDart) return "wave";
		if (player->m_isSpider) return "spider";
		if (player->m_isRobot) return "robot";
		if (player->m_isShip) return "ship";
		if (player->m_isBird) return "ufo";
		if (player->m_isSwing) return "swing";
		if (player->m_isPlatformer) return "platformer";
		return "cube";
	}

	static char const* vehicleSizeName(PlayerObject* player) {
		return player->m_vehicleSize < 1.0f ? "mini" : "normal";
	}

	static void logSlopeFallback(PlayerObject* player, char const* reason, GameObject* slope = nullptr) {
		if (!config::debugModeEnabled) return;
		log::debug("slope prediction fallback p{}: gamemode={}, size={}, vehicleSize={}, input={}, reason={}, slope={}, onSlope={}, wasOnSlope={}, "
			"upsideDown={}, flying={}, ball={}, spider={}, holdingJump={}",
			player->isPlayer1() ? 1 : 2, playerGamemode(player), vehicleSizeName(player), player->m_vehicleSize,
			g_diagnosticInputIsPress ? "press" : "release",
			reason, slope ? slope->m_uniqueID : 0, player->m_isOnSlope,
			player->m_wasOnSlope, player->m_isUpsideDown, player->isFlying(), player->m_isBall, player->m_isSpider,
			isHoldingJump(player));
	}

	static bool isPredictableSurfaceSlope(PlayerObject* player, GameObject* slope) {
#ifdef GEODE_IS_IOS
		// GameObject slope helpers are not exported on iOS; use best-effort baseline.
		return false;
#endif
		if (!slope || slope->getType() != GameObjectType::Slope) return false;
		if (!player->isInBasicMode() && !player->isFlying() && !player->m_isBall &&
			!player->m_isSpider) return false;
		if (slope->getGroupDisabled() || slope->m_slopeIsHazard) return false;
		if (player->m_isUpsideDown != portableSlopeFloorTop(slope)) return false;
		return true;
	}

	// [static-slope prediction] already-riding maintained slope contact.
	static bool canPredictStaticCurrentSlope(PlayerObject* player) {
		return player->m_isOnSlope && isPredictableSurfaceSlope(player, player->m_currentSlope);
	}

	// PlayerObject::collidedWithSlopeInternal sets m_slopeRotation to this target before
	// the feet/collision checks. The target (not the visually interpolated node rotation)
	// is what the next tick's cos(m_slopeRotation) player-feet check reads.
	static float predictSlopeRotationTarget(PlayerObject* player, bool slidingDown, bool backwardsRamp,
		bool movingLeft, float slopeAngle) {
		int flip = player->flipMod();
		int yDirMod = slidingDown ? flip : -flip;
		int dirMod = backwardsRamp ? -yDirMod : yDirMod;
		int xDirMod = movingLeft ? -dirMod : dirMod;
		int sidewaysMod = player->m_isSideways ? -xDirMod : xDirMod;
		return static_cast<float>(sidewaysMod) *
			CC_DEGREES_TO_RADIANS(CC_RADIANS_TO_DEGREES(slopeAngle));
	}

	// [static-slope prediction] PlayerObject::collidedWithSlopeInternal's static-slope
	// surface calculation. PlayerObject::getObjectRect is at the proposed position in vanilla.
	static std::optional<float> getStaticSlopeY(
		PlayerObject* player, GameObject* slope, const CCPoint& proposedPos,
		const CCPoint& tickDelta = CCPoint(0.0f, 0.0f), bool* wasMaxOut = nullptr,
		bool* wasMinOut = nullptr, float slopeTolerance = 0.0f) {
		if (!slope) return std::nullopt;
		if (wasMaxOut) *wasMaxOut = false;
		if (wasMinOut) *wasMinOut = false;
		CCRect slopeRect = slope->getObjectRect();
		slopeRect.origin.x += tickDelta.x;
		slopeRect.origin.y += tickDelta.y;
		CCRect playerRect = getPlayerRect(player, proposedPos);

		float playerRadius = playerRect.size.height * 0.5f;
		float slopeAngle = portableGetSlopeAngle(slope);
		float playerSlopeOffset = (playerRect.size.height / std::cos(slopeAngle)) * 0.5f;
		float slopeY = static_cast<float>(slope->slopeYPos(proposedPos.x - tickDelta.x)) + tickDelta.y;
		bool isFloorTop = portableSlopeFloorTop(slope);

		if (!isFloorTop) {
			float maxY = (playerRadius + slopeRect.getMaxY()) - slopeTolerance;
			slopeY = slopeY + playerSlopeOffset - slopeTolerance;
			if (slopeY >= maxY) { slopeY = maxY; if (wasMaxOut) *wasMaxOut = true; }
			if (slopeY <= slopeRect.getMinY()) { slopeY = slopeRect.getMinY(); if (wasMinOut) *wasMinOut = true; }
		} else {
			float minY = (slopeRect.getMinY() - playerRadius) + slopeTolerance;
			slopeY = slopeY - playerSlopeOffset + slopeTolerance;
			if (slopeY <= minY) { slopeY = minY; if (wasMaxOut) *wasMaxOut = true; }
			if (slopeY >= slopeRect.getMaxY()) { slopeY = slopeRect.getMaxY(); if (wasMinOut) *wasMinOut = true; }
		}

		return slopeY;
	}

	// [static-slope entry prediction] the same surface equation plus the collide test from
	// collidedWithSlopeInternal's upright case1 branch. returns proposed y when the static
	// slopes are checked but none is contacted. nullopt means fallback is still required.
	static std::optional<float> getPredictedSlopeY(
		PlayerObject* player, const CCPoint& proposedPos, float physicsDt, bool& outContact,
		bool& outSafeGraze, bool& outPushUp, bool& outDontHitGround, bool& outFlying,
		bool& outHasSlopeVelocity, double& outSlopeVelocity, GameObject*& outSlope,
		bool& outWasOnSlope, double& outLastSlopeYVelocity, double& outGroundYVelocity,
		CCPoint& outTickDelta, bool& outHasRotation, float& outRotationTarget,
		bool& outWrongSide, bool& outKnockDown) {
		outContact = false;
		outSafeGraze = false;
		outPushUp = false;
		outDontHitGround = false;
		outFlying = player->isFlying();
		outHasSlopeVelocity = false;
		outSlopeVelocity = 0.0;
		outSlope = nullptr;
		outWasOnSlope = false;
		outLastSlopeYVelocity = 0.0;
		outGroundYVelocity = 0.0;
		outTickDelta = CCPoint(0.0f, 0.0f);
		outHasRotation = false;
		outRotationTarget = 0.0f;
		outWrongSide = false;
		outKnockDown = false;
		if (!player->isInBasicMode() && !outFlying && !player->m_isBall && !player->m_isSpider) {
			logSlopeFallback(player, "unsupported-mode");
			return std::nullopt;
		}

		if (player->m_isOnSlope) {
			if (!canPredictStaticCurrentSlope(player)) {
				logSlopeFallback(player, "on-slope-not-predictable", player->m_currentSlope);
				return std::nullopt;
			}
			auto delta = getPredictedSlopeDelta(player, player->m_currentSlope, physicsDt);
			if (!delta) {
				logSlopeFallback(player, "on-slope-no-move-delta", player->m_currentSlope);
				return std::nullopt;
			}
			outContact = true;
			GameObject* slope = player->m_currentSlope;
			outSlope = slope;
			outWasOnSlope = player->m_wasOnSlope;
			outTickDelta = *delta;
			CCRect slopeRect = slope->getObjectRect();
			slopeRect.origin.x += delta->x;
			slopeRect.origin.y += delta->y;
			bool slopeWasMax = false;
			bool slopeWasMin = false;
			bool slopeIntersection = player->m_wasOnSlope &&
				player->m_collidingWithSlopeId != slope->m_uniqueID &&
				player->m_isCurrentSlopeTop != portableSlopeFloorTop(slope);
			// m_isLastSlopeTop is bound as m_isCurrentSlopeTop in 2.2091; m_playerScale
			// is not a binding field, so use the player's actual node scale.
			float slopeTolerance = slopeIntersection ? 20.0f * player->getScale() : 0.0f;
			auto surfaceY = getStaticSlopeY(
				player, slope, proposedPos, *delta, &slopeWasMax, &slopeWasMin, slopeTolerance);
			if (!surfaceY) {
				logSlopeFallback(player, "on-slope-no-surface", slope);
				return std::nullopt;
			}
			bool slidingDown = !slope->m_slopeUphill;
			if (player->m_isGoingLeft) slidingDown = !slidingDown;
			if (player->m_isUpsideDown) slidingDown = !slidingDown;
			bool backwardsRamp = false;
			double tickDt = physicsDt / 60.0;
			double playerDeltaX = player->m_playerSpeed * player->m_speedMultiplier * tickDt;
			if (delta->x > playerDeltaX) {
				backwardsRamp = (!player->m_isUpsideDown && slidingDown) ||
					(player->m_isUpsideDown && !slidingDown);
				slidingDown = !slidingDown;
			}
			auto* fields = static_cast<SIPlayerObject*>(player)->m_fields.operator->();
			if (fields->m_predSlopeValid && player->m_wasOnSlope) {
				bool isInvalidPos = fields->m_predLastSlopeYPos == *surfaceY;
				bool isClamped = (slopeWasMax && fields->m_predSlopeWasMax) ||
					(slopeWasMin && fields->m_predSlopeWasMin);
				bool isValidSlopeMove = (delta->y != 0.0f) && isClamped && !player->m_isDashing;
				if (isInvalidPos || isValidSlopeMove) {
					outContact = false; outSlope = nullptr; outHasSlopeVelocity = false;
					return std::optional<float>(proposedPos.y);
				}
			}
			// collidedWithSlopeInternal: a previously-riding player above/below the slope by
			// more than the slide stickiness is already leaving it; return without contact.
			if (player->m_wasOnSlope) {
				CCRect playerRect = getPlayerRect(player, proposedPos);
				float slopeRotation = player->m_slopeRotation;
				if (fields->m_predSlopeValid && fields->m_predSlopeID == slope->m_uniqueID) {
					slopeRotation = fields->m_predSlopeRotation;
				}
				float playerH = (playerRect.size.height * 0.5f) / std::cos(slopeRotation);
				float stickiness = slidingDown ? 4.0f : 0.0f;
				float playerFeet = !player->m_isUpsideDown ? (proposedPos.y - playerH) - stickiness :
					(proposedPos.y + playerH) + stickiness;
				if (!player->m_isUpsideDown && slopeRect.getMaxY() < playerFeet) {
					outContact = false; outSlope = nullptr; return std::optional<float>(proposedPos.y);
				}
				if (player->m_isUpsideDown && slopeRect.origin.y > playerFeet) {
					outContact = false; outSlope = nullptr; return std::optional<float>(proposedPos.y);
				}
			}
			bool touchingNormally = player->m_isUpsideDown ? proposedPos.y > *surfaceY :
				proposedPos.y < *surfaceY;
			if (!touchingNormally || slidingDown && player->m_isDart && isHoldingJump(player) &&
				portableSlopeFloorTop(slope) == player->m_isUpsideDown) {
				outContact = false;
				outSlope = nullptr;
				outHasSlopeVelocity = false;
				return std::optional<float>(proposedPos.y);
			}
			double newSlopeYVelocity = slopeRect.size.height / slopeRect.size.width /
				(player->m_playerSpeed * player->m_speedMultiplier);
			outLastSlopeYVelocity = newSlopeYVelocity;
			// predicted slope state is only valid for the same slope and orientation next tick
			CCPoint slopeObservedDelta = slope->getRealPosition() - slope->getLastPosition();
			bool saved = fields->m_predSlopeValid && fields->m_predSlopeOn && player->m_wasOnSlope &&
				fields->m_predSlopeWasOn == player->m_wasOnSlope &&
				slope->m_uniqueID == fields->m_predSlopeID &&
				portableSlopeFloorTop(slope) == fields->m_predSlopeFloorTop &&
				slope->m_slopeUphill == fields->m_predSlopeUphill &&
				portableGetSlopeAngle(slope) == fields->m_predSlopeAngle &&
				std::abs(slopeObservedDelta.x - fields->m_predSlopeTickDelta.x) < 0.001f &&
				std::abs(slopeObservedDelta.y - fields->m_predSlopeTickDelta.y) < 0.001f &&
				std::abs(player->m_groundYVelocity - fields->m_predGroundYVelocity) < 0.001;
			// the two early returns in collidedWithSlopeInternal that rely on state from the
			// previous predicted tick. Returning without contact leaves position/state untouched.
			if (saved && fields->m_predSlopeVelocity * player->flipMod() > 0.0) {
				if (slidingDown && fields->m_predSlopeFloorTop == portableSlopeFloorTop(slope) &&
					fields->m_predSlopeFloorTop == player->m_isUpsideDown) {
					outContact = false;
					outSlope = nullptr;
					return std::optional<float>(proposedPos.y);
				}
				if (fields->m_predLastSlopeYVelocity > newSlopeYVelocity) {
					outContact = false;
					outSlope = nullptr;
					return std::optional<float>(proposedPos.y);
				}
			}
			// Dart holding jump while sliding away from the slope: vanilla returns before
			// changing the slope position or state.
			if (slidingDown && player->m_isDart && isHoldingJump(player) &&
				portableSlopeFloorTop(slope) == player->m_isUpsideDown) {
				outContact = false;
				outSlope = nullptr;
				return std::optional<float>(proposedPos.y);
			}
			outPushUp = outFlying && isHoldingJump(player) && !slidingDown;
			outDontHitGround = outPushUp;
			double magnitude = std::min(1.1, 0.8 / portableGetSlopeAngle(slope)) * newSlopeYVelocity * 1.4;
			if (slidingDown && !backwardsRamp) magnitude *= -1.0;
			outSlopeVelocity = magnitude * player->flipMod() * ((outFlying || player->m_isBall) ? 0.75 : 1.0);
			outHasSlopeVelocity = true;
			outHasRotation = true;
			outRotationTarget = predictSlopeRotationTarget(player, slidingDown, backwardsRamp,
				player->m_isGoingLeft, portableGetSlopeAngle(slope));
			// m_groundYVelocity is the slope's predicted positive Y motion per physics second.
			float dt = physicsDt / 60.0f;
			if (dt > 0.0f && !player->m_isUpsideDown && delta->y > 0.0f) {
				outGroundYVelocity = delta->y / dt;
			} else if (dt > 0.0f && player->m_isUpsideDown && delta->x > 0.0f) {
				outGroundYVelocity = delta->x / dt;
			}
			fields->m_predLastSlopeYPos = *surfaceY;
			fields->m_predSlopeWasMax = slopeWasMax;
			fields->m_predSlopeWasMin = slopeWasMin;
			return surfaceY;
		}

		bool foundContact = false;
		float contactedY = proposedPos.y;
		for (const auto& [id, slope] : player->m_potentialSlopeMap) {
			(void) id;
			if (!slope || slope->getGroupDisabled()) continue;

			if (!isPredictableSurfaceSlope(player, slope)) {
				// [case2 wrong-side] port the non-damaging flying/Ball/Spider path. Dart has
				// extra allowDartSlideTimer/damage rules and stays on fallback.
				bool flying = player->isFlying();
				bool ball = player->m_isBall;
				bool basicLike = player->isInBasicMode() || player->m_isSpider;
				if (!flying && !ball && !basicLike) {
					logSlopeFallback(player, "wrong-side-unsupported-mode", slope);
					return std::nullopt;
				}
				// RENAMED_BINDINGS maps m_allowDartSlideTimer to binding m_stateDartSlide.
				// A wrong-side Dart contact is non-lethal only while this timer is positive.
				if (player->m_isDart && player->m_stateDartSlide <= 0) {
					logSlopeFallback(player, "wrong-side-dart-slide-timer", slope);
					return std::nullopt;
				}
				if (player->m_wasOnSlope || player->m_isOnSlope) {
					logSlopeFallback(player, "wrong-side-was-on-slope", slope);
					return std::nullopt;
				}
				if (slope->m_slopeIsHazard || slope->getType() != GameObjectType::Slope) {
					logSlopeFallback(player, "wrong-side-hazard-or-type", slope);
					return std::nullopt;
				}
				auto delta = getPredictedSlopeDelta(player, slope, physicsDt);
				if (!delta) {
					logSlopeFallback(player, "wrong-side-no-move-delta", slope);
					return std::nullopt;
				}
				CCRect slopeRect = slope->getObjectRect();
				slopeRect.origin.x += delta->x;
				slopeRect.origin.y += delta->y;
				if (!slopeRect.intersectsRect(getPlayerRect(player, proposedPos))) continue;

				// [case2: wrong-side head hit] only the deterministic non-damaging graze is
				// predicted. Any real hit, safe-mode contact, or previously hit state falls back.
				auto surfaceY = getStaticSlopeY(player, slope, proposedPos, *delta);
				if (!surfaceY) {
					logSlopeFallback(player, "wrong-side-no-surface", slope);
					return std::nullopt;
				}
				bool slidingDown = !slope->m_slopeUphill;
				if (player->m_isGoingLeft) slidingDown = !slidingDown;
				if (player->m_isUpsideDown) slidingDown = !slidingDown;
				bool backwardsRamp = false;
				float tickDt = physicsDt / 60.0f;
				double playerDeltaX = player->m_playerSpeed * player->m_speedMultiplier * tickDt;
				if (delta->x > playerDeltaX) {
					backwardsRamp = (!player->m_isUpsideDown && slidingDown) ||
						(player->m_isUpsideDown && !slidingDown);
					slidingDown = !slidingDown;
				}
				bool touching = player->m_isUpsideDown ? proposedPos.y < *surfaceY :
					proposedPos.y > *surfaceY;
				float slideStickiness = slidingDown ? 0.0f : 0.0f;
				if (!slidingDown && flying && isHoldingJump(player)) slideStickiness = 1.0f;
				bool special = (!flying || !slidingDown); // slopeIntersection=false and not on slope
				bool stickyTouch = player->m_isUpsideDown ?
					(proposedPos.y < *surfaceY + slideStickiness) :
					(proposedPos.y > *surfaceY - slideStickiness);
				bool collide = touching || (special && stickyTouch);
				if (!collide) continue;
				if (!flying && !ball) {
					// Cube/Robot/Spider wrong-side head hit: only the harmless graze is predicted.
					if (player->m_stateHitHead >= 1 || player->isSafeMode(0.1f) || player->isSafeFlip(0.1f)) {
						return std::nullopt;
					}
					bool stillHitting = player->m_isUpsideDown ? proposedPos.y + 2.0f < *surfaceY :
						proposedPos.y - 2.0f > *surfaceY;
					if (stillHitting) return std::nullopt; // would destroy the player
					if (foundContact || outSafeGraze) return std::nullopt;
					outSafeGraze = true;
					continue;
				}

				// Flying modes (except Dart) and Ball slide along a wrong-side slope without
				// destroying the player. This branch replaces hitGround with the case2 clamps.
				if (foundContact || outSafeGraze) return std::nullopt;
				foundContact = true;
				contactedY = *surfaceY;
				outWrongSide = true;
				outKnockDown = flying && !isHoldingJump(player) && slidingDown;
				outDontHitGround = !isHoldingJump(player) && (flying || ball) && slidingDown &&
					player->m_wasOnSlope;
				outPushUp = false;
				outSlope = slope;
				outWasOnSlope = player->m_wasOnSlope;
				outTickDelta = *delta;
				double newSlopeYVelocity = slope->getObjectRect().size.height /
					slope->getObjectRect().size.width /
					(player->m_playerSpeed * player->m_speedMultiplier);
				outLastSlopeYVelocity = newSlopeYVelocity;
				double magnitude = std::min(1.1, 0.8 / portableGetSlopeAngle(slope)) * newSlopeYVelocity * 1.4;
				if (slidingDown && !backwardsRamp) magnitude *= -1.0;
				outSlopeVelocity = magnitude * player->flipMod() *
					((flying || player->m_isBall) ? 0.75 : 1.0);
				outHasSlopeVelocity = true;
				outHasRotation = true;
				outRotationTarget = predictSlopeRotationTarget(player, slidingDown, backwardsRamp,
					player->m_isGoingLeft, portableGetSlopeAngle(slope));
				continue;
			}

			CCRect slopeRect = slope->getObjectRect();
			CCRect insetRect = CCRectMake(slopeRect.origin.x, slopeRect.origin.y + 1.0f,
				slopeRect.size.width, slopeRect.size.height - 2.0f);
			auto delta = getPredictedSlopeDelta(player, slope, physicsDt);
			if (!delta) return std::nullopt;
			insetRect.origin.x += delta->x;
			insetRect.origin.y += delta->y;
			if (!getPlayerRect(player, proposedPos).intersectsRect(insetRect)) continue;

			bool slopeIntersection = player->m_wasOnSlope &&
				player->m_collidingWithSlopeId != slope->m_uniqueID &&
				player->m_isCurrentSlopeTop != portableSlopeFloorTop(slope);
			float slopeTolerance = slopeIntersection ? 20.0f * player->getScale() : 0.0f;
			auto surfaceY = getStaticSlopeY(player, slope, proposedPos, *delta, nullptr, nullptr, slopeTolerance);
			if (!surfaceY) return std::nullopt;

			// slidingDown is set from the slope's uphill direction and inverted when moving left.
			bool slidingDown = !slope->m_slopeUphill;
			if (player->m_isGoingLeft) slidingDown = !slidingDown;
			if (player->m_isUpsideDown) slidingDown = !slidingDown;
			bool backwardsRamp = false;
			float tickDt = physicsDt / 60.0f;
			double playerDeltaX = player->m_playerSpeed * player->m_speedMultiplier * tickDt;
			if (delta->x > playerDeltaX) {
				backwardsRamp = (!player->m_isUpsideDown && slidingDown) ||
					(player->m_isUpsideDown && !slidingDown);
				slidingDown = !slidingDown;
			}
			float slideStickiness = slidingDown;
			// m_isJumping is not in the 2.2091 binding; ground contact is equivalent for the
			// non-flying Cube/Robot path (an airborne jump relies on touchingNormally instead).
			// For flying modes the `(!m_isJumping || isFlying())` term is true, but ship
			// holding jump suppresses the sticky-landing special case.
			bool special = outFlying ? (slidingDown && (!player->m_isShip || !isHoldingJump(player))) :
				(slidingDown && (player->m_isOnGround || player->m_touchingGround));
			bool touchingNormally = player->m_isUpsideDown ? proposedPos.y > *surfaceY :
				proposedPos.y < *surfaceY;
			bool sticking = player->m_isUpsideDown ? proposedPos.y > *surfaceY - slideStickiness :
				proposedPos.y < *surfaceY + slideStickiness;
			bool collide = touchingNormally || (special && sticking);
			if (!collide) continue;
			// same early return as the already-on-slope case for Dart holding jump downhill.
			if (slidingDown && player->m_isDart && isHoldingJump(player) &&
				portableSlopeFloorTop(slope) == player->m_isUpsideDown) {
				continue;
			}

			// multiple touching slopes need the engine's slopeIntersection ordering
			if (foundContact) return std::nullopt;
			foundContact = true;
			contactedY = *surfaceY;
			outSlope = slope;
			outWasOnSlope = player->m_wasOnSlope;
			outTickDelta = *delta;
			double newSlopeYVelocity = slopeRect.size.height / slopeRect.size.width /
				(player->m_playerSpeed * player->m_speedMultiplier);
			outLastSlopeYVelocity = newSlopeYVelocity;
			// case1 push-up: holding jump while flying uphill or on a flat slope. In the
			// non-platformer path this also sets dontHitGround, so hitGround must not run.
			bool pushUp = outFlying && isHoldingJump(player) && !slidingDown;
			outPushUp = pushUp;
			outDontHitGround = pushUp;
			double magnitude = std::min(1.1, 0.8 / portableGetSlopeAngle(slope)) * newSlopeYVelocity * 1.4;
			if (slidingDown && !backwardsRamp) magnitude *= -1.0;
			outSlopeVelocity = magnitude * player->flipMod() * ((outFlying || player->m_isBall) ? 0.75 : 1.0);
			outHasSlopeVelocity = true;
			outHasRotation = true;
			outRotationTarget = predictSlopeRotationTarget(player, slidingDown, backwardsRamp,
				player->m_isGoingLeft, portableGetSlopeAngle(slope));
			float dt = tickDt;
			if (dt > 0.0f && !player->m_isUpsideDown && delta->y > 0.0f) {
				outGroundYVelocity = delta->y / dt;
			} else if (dt > 0.0f && player->m_isUpsideDown && delta->x > 0.0f) {
				outGroundYVelocity = delta->x / dt;
			}
		}

		if (outSafeGraze) {
			if (foundContact) return std::nullopt;
			return std::optional<float>(proposedPos.y);
		}
		outContact = foundContact;
		return foundContact ? std::optional<float>(contactedY) : std::optional<float>(proposedPos.y);
	}

	// PlayerObject::collidedWithObjectInternal
	// false for a block it can't predict yet
	static bool collideWithBlock(PlayerObject* player, GameObject* block, PlayerBlockCollisionState& playerState,
		bool predictsStaticSlope) {
		if (!predictsStaticSlope && (player->m_isOnSlope || !player->m_potentialSlopeMap.empty())) return false;

		// a head hit with an F block flips gravity, which changes how the next block collides
		if (playerState.m_headHitFlippedGravity) return false;

		// moving blocks make the player snap from further inside them (by how fast they move) and change its velocity
		CCPoint blockPos = block->getRealPosition();
		CCPoint lastBlockPos = block->getLastPosition();
		bool blockIsMoving = blockPos.x != lastBlockPos.x || blockPos.y != lastBlockPos.y;
		if (blockIsMoving) return false;

		// how far into the block the player can be and still get snapped out instead of dying
		double margin = 10.0;
		if (player->m_stateScale > 0) margin = 15.0;
		if (player->isFlying()) margin = 6.0;

		float halfHitboxHeight = player->getObjectRect().size.height * 0.5f;
		double movedY = playerState.m_pos.y - playerState.m_lastPos.y;

		// the player's bottom and top edges pulled in by the margin
		// (the current one and the one from the last tick)
		// vanilla calculates these as "feet" and "head" edges that swap when upside down
		// but this ends up being equivalent

		double bottomEdge = static_cast<double>(playerState.m_pos.y - halfHitboxHeight) + margin;
		double lastBottomEdge = bottomEdge - movedY;
		double topEdge = static_cast<double>(playerState.m_pos.y + halfHitboxHeight) - margin;
		double lastTopEdge = topEdge - movedY;

		CCRect blockRect = block->getObjectRect();
		double blockTop = blockRect.getMaxY();
		double blockBottom = blockRect.getMinY();

		bool cameFromAbove = bottomEdge >= blockTop || lastBottomEdge >= blockTop;
		bool cameFromBelow = topEdge <= blockBottom || lastTopEdge <= blockBottom;

		bool isUpsideDown = player->m_isUpsideDown;

		int lastTouchedBlockID = isUpsideDown ? player->m_prevCollisionBottom : player->m_prevCollisionTop;
		bool wasTouchingBlock = block->m_uniqueID == lastTouchedBlockID;

		// flying modes and ball (or any mode with these states) snap to either side of a block,
		// everything else only to the side gravity pulls it into
		bool isEitherSideMode = player->isFlying() || player->m_isBall;
		bool hasEitherSideState = player->m_stateHitHead > 0 || player->m_stateFlipGravity > 0;
		bool snapsEitherSide = !block->m_isPassable && (isEitherSideMode || hasEitherSideState);

		// D block is m_stateDartSlide > 0
		bool canSnap = !player->m_isDart || player->m_stateDartSlide > 0;
		bool canSnapOnTop = canSnap && (!isUpsideDown || snapsEitherSide);
		bool canSnapUnder = canSnap && (isUpsideDown || snapsEitherSide);

		bool snapsOnTop = canSnapOnTop && cameFromAbove;
		bool snapsUnder = !snapsOnTop && canSnapUnder && (cameFromBelow || wasTouchingBlock);

		if (!snapsOnTop && !snapsUnder) {
			if (block->m_isPassable) return true;

			CCPoint offset = playerState.m_pos - player->getPosition();
			CCRect innerRect = player->getObjectRect(0.3f, 0.3f);
			innerRect.origin = innerRect.origin + offset;
			return !innerRect.intersectsRect(blockRect);
		}

		// moving down away from the bottom or up away from the top of a still block does nothing
		bool isMovingAwayFromBlock = snapsOnTop ? playerState.m_yVelocity > 0.0 : playerState.m_yVelocity < 0.0;
		if (isMovingAwayFromBlock) return true;

		double snappedY = snapsOnTop ? blockTop + halfHitboxHeight : blockBottom - halfHitboxHeight;

		playerState.m_pos.y = static_cast<float>(snappedY);
		if (player->isInNormalMode()) nudgeXToBlock(player, block, playerState);
		playerState.m_yVelocity = 0.0;

		bool isBlockOnHeadSide;
		if (!isUpsideDown) {
			isBlockOnHeadSide = blockBottom >= bottomEdge || blockBottom >= lastBottomEdge;
		} else {
			isBlockOnHeadSide = topEdge >= blockTop || lastTopEdge >= blockTop;
		}

		// F block is m_stateFlipGravity > 0
		playerState.m_headHitFlippedGravity = isBlockOnHeadSide && player->m_stateFlipGravity > 0;

		return true;
	}

	// GJBaseGameLayer::checkCollisions' solid block loop
	// false when any block in it can't be predicted yet
	static bool collideWithBlocks(
		PlayerObject* player, PlayerBlockCollisionState& playerState, bool predictsStaticSlope) {
		CCArray* blocks = player->m_gameLayer->staticObjectsInRect(getPlayerRect(player, playerState.m_pos), true);

		// vanilla checks them in reverse, re-reading the player's hitbox after each one
		for (int i = static_cast<int>(blocks->count()) - 1; i >= 0; i--) {
			auto* block = static_cast<GameObject*>(blocks->objectAtIndex(i));
			if (block->getGroupDisabled()) continue;

			// the current static slope is evaluated by getStaticCurrentSlopeY. a different
			// intersecting slope is still ambiguous and must stay on fallback.
			if (predictsStaticSlope && isPredictableSurfaceSlope(player, block)) {
				continue;
			}

			if (block->getType() != GameObjectType::Solid) return false;

			bool isTouchingBlock = getPlayerRect(player, playerState.m_pos).intersectsRect(block->getObjectRect());
			if (!isTouchingBlock) continue;

			if (!collideWithBlock(player, block, playerState, predictsStaticSlope)) return false;
		}

		return true;
	}

	struct CollidedYResult {
		float y;
		double yVelocity;
		bool slopeContact;
		bool slopeIsOnGround;
		bool slopeSafeGraze;
		bool slopePushUp;
		bool slopeHitGround;
		bool slopeFlying;
		bool hasSlopeVelocity;
		double slopeVelocity;
		GameObject* slopeObject;
		bool slopeWasOn;
		double slopeLastYVelocity;
		double slopeGroundYVelocity;
		CCPoint slopeTickDelta;
		float slopeRotationTarget;
	};

	// GJBaseGameLayer::checkCollisions
	// the ypos it would leave the player at
	// given where PlayerObject::update moved it from and to, and the y velocity it left the player with
	// nullopt for a tick it can't predict yet
	static std::optional<CollidedYResult> getCollidedY(
		PlayerObject* player, const CCPoint& lastPos, const CCPoint& pos, double yVelocity,
		float tickPhysicsDt) {
		if (player->m_isSideways || player->m_isPlatformer) return std::nullopt;
		// collision results are not meaningful across a death/respawn or teleport. Their
		// positions can jump to another part of the level, as seen in the p1 mismatch logs.
		if (player->m_isDead || player->m_wasTeleported) return std::nullopt;

		std::optional<float> predictedSlopeY;
		bool slopeContact = false;
		bool slopeIsOnGround = false;
		bool slopeSafeGraze = false;
		bool slopePushUp = false;
		bool slopeDontHitGround = false;
		bool slopeFlying = false;
		bool hasSlopeVelocity = false;
		double slopeVelocity = 0.0;
		GameObject* slopeObject = nullptr;
		bool slopeWasOn = false;
		double slopeLastYVelocity = 0.0;
		double slopeGroundYVelocity = 0.0;
		CCPoint slopeTickDelta;
		bool hasSlopeRotation = false;
		float slopeRotationTarget = 0.0f;
		bool slopeWrongSide = false;
		bool slopeKnockDown = false;
		if (player->m_isOnSlope || !player->m_potentialSlopeMap.empty()) {
			predictedSlopeY = getPredictedSlopeY(player, pos, tickPhysicsDt, slopeContact, slopeSafeGraze,
				slopePushUp, slopeDontHitGround, slopeFlying, hasSlopeVelocity, slopeVelocity, slopeObject,
				slopeWasOn, slopeLastYVelocity, slopeGroundYVelocity, slopeTickDelta,
				hasSlopeRotation, slopeRotationTarget, slopeWrongSide, slopeKnockDown);
			if (!predictedSlopeY) return std::nullopt;
			if (slopeContact) {
				if (slopeWrongSide) {
					// case2: landedCorrectSide is false, so vanilla clamps into the slope-normal
					// direction instead of calling hitGround. knockDown then forces at least ±2.
					if (!player->m_isUpsideDown && yVelocity > 0.0) yVelocity = 0.0;
					if (player->m_isUpsideDown && yVelocity < 0.0) yVelocity = 0.0;
					if (slopeKnockDown) {
						if (!player->m_isUpsideDown && yVelocity > -2.0) yVelocity = -2.0;
						if (player->m_isUpsideDown && yVelocity < 2.0) yVelocity = 2.0;
					}
				} else
				// collidedWithSlopeInternal calls hitGround, which zeroes m_yVelocity. It then
				// restores a sufficiently strong incoming velocity after hitGround.
				// pushUp sets dontHitGround in collidedWithSlopeInternal, so this block is skipped.
				if (!slopeDontHitGround) {
					double incoming = yVelocity;
					bool preservesImpact = (!player->m_isUpsideDown && incoming > 5.0) ||
						(player->m_isUpsideDown && incoming < -5.0);
					if (!preservesImpact) yVelocity = 0.0;
					// hitGround sets m_isOnGround only when relative velocity is <= 5.
					slopeIsOnGround = !preservesImpact;
				}
				if (slopePushUp) {
					// later in collidedWithSlopeInternal, pushUp clamps velocity toward the sky
					if (!player->m_isUpsideDown && yVelocity < 2.0) yVelocity = 2.0;
					if (player->m_isUpsideDown && yVelocity > -2.0) yVelocity = -2.0;
				}
			}
		}
		bool predictsStaticSlope = predictedSlopeY.has_value();

		// A moving block can sweep into the player after the player's proposed position
		// has already cleared the block's old position. If the player is standing on a
		// moving block, don't claim the tick is predictable just because collideWithBlocks
		// no longer sees that block at its old position.
		// [Robot moving-platform fix] report the tick as unpredictable so inputs.cpp can fall back to vanilla
		if ((player->m_isOnGround || player->m_touchingGround) && player->m_lastGroundObject) {
			CCPoint groundPos = player->m_lastGroundObject->getRealPosition();
			const CCPoint& lastGroundPos = player->m_lastGroundObject->getLastPosition();

			if (groundPos.x != lastGroundPos.x || groundPos.y != lastGroundPos.y) return std::nullopt;
		}

		// left of x = -30, vanilla either pushes the player back or marks it out of bounds
		if (pos.x < -30.0f) return std::nullopt;

		float currentY = pos.y;
		bool isOutOfBounds = false;

		// m_unkAngle1 is the player's "height" (separate from hitbox height, but still matches for some gamemodes)
		float halfModeHeight = player->m_unkAngle1 * 0.5f;
		float miniOffset = 0.0f;
		if (player->m_vehicleSize != 1.0f) miniOffset = (1.0f - player->m_vehicleSize) * halfModeHeight;

		GJBaseGameLayer* gameLayer = player->m_gameLayer;
		GJGameState& gameState = gameLayer->m_gameState;

		// "portal bounds" are the floor and ceiling that ship, ball, ufo, wave, spider, and swing (and anything in dual)
		// get instead of the level floor, unless free mode is on
		bool usesPortalBounds = (player->usingWallLimitedMode() || gameState.m_isDualMode) && !gameState.m_isFreeMode;

		// level floor
		float levelFloorSnapY = (halfModeHeight + 90.0f) - miniOffset;
		bool isBelowFloor = currentY < levelFloorSnapY && !usesPortalBounds;
		if (!isBelowFloor) {
			bool isAboveLevel = currentY > (miniOffset + gameLayer->m_maxGameplayY);
			if (isAboveLevel) isOutOfBounds = true;
		} else if (player->m_isUpsideDown) {
			// vanilla returns right after an upside down snap, skipping everything below
		if (player->isSafeFlip(0.1f)) {
			return CollidedYResult{levelFloorSnapY, yVelocity, false, false, false,
				false, false, false, false, 0.0, nullptr, false, 0.0, 0.0, CCPoint(), 0.0f};
		}
			isOutOfBounds = true;
		} else {
			// [level-floor snap fix] the predicted velocity has already had gravity applied,
			// and m_isRising is stale during input-time prediction. Vanilla's actual collision
			// snaps every upright player below the level floor; use the observed branch, not
			// either of those unreliable predicates.
			currentY = levelFloorSnapY;
			yVelocity = 0.0;
		}

		// portal floor and ceiling
		if (usesPortalBounds && !player->m_wasTeleported) {
			float portalCeilingSnapY = (gameLayer->getMaxPortalY() - halfModeHeight) + miniOffset;
			float portalFloorSnapY = (gameLayer->getMinPortalY() + halfModeHeight) - miniOffset;

			// the out of bounds checks read m_wasOnSlope after checkCollisions sets it to m_isOnSlope
			// but this is before checkCollisions runs, so using m_isOnSlope is the equivalent
			bool wasOnSlope = player->m_isOnSlope;

			bool isShipHolding = player->m_isShip && player->m_jumpBuffered;

			// while the portal floor/ceiling is moving (the gradual animation),
			// vanilla can put the velocity from before the snap back
			// m_maxPortalY is getMaxPortalY() from the end of the last tick
			float portalMovedY = gameLayer->getMaxPortalY() - gameState.m_maxPortalY;
			bool canRestoreVelocity = player->canStickToGround() && portalMovedY != 0.0f;

			float preSnapYVelocity = static_cast<float>(yVelocity);

			if (currentY > portalCeilingSnapY) {
				bool isFarPastCeiling = currentY > (portalCeilingSnapY + halfModeHeight);
				bool isBasicModeHeadHit = !player->m_isUpsideDown && player->destroyFromHitHead();
				bool diesFromHeadHit = isBasicModeHeadHit && !player->isSafeHeadTest();

				if (diesFromHeadHit || (wasOnSlope && isFarPastCeiling)) {
					isOutOfBounds = true;
				} else {
					currentY = portalCeilingSnapY;

					// yes, "hitGround" is called for the ceiling as well 🤦‍♂️
					bool callsHitGround = yVelocity > 0.0;

					// vanilla zeroes the velocity here during pushDown on a head hit
					// or hitGround when moving into the ceiling
					if (isBasicModeHeadHit || callsHitGround) yVelocity = 0.0;

					bool restoresVelocity;
					if (!player->m_isUpsideDown) {
						restoresVelocity = isShipHolding && portalMovedY > 0.0f;
					} else {
						restoresVelocity = canRestoreVelocity && static_cast<double>(preSnapYVelocity) > yVelocity;
					}

					if (restoresVelocity) yVelocity = physics::roundVelocity(preSnapYVelocity);
				}
			} else if (currentY < portalFloorSnapY) {
				bool isFarPastFloor = currentY < (portalFloorSnapY - halfModeHeight);
				bool isBasicModeHeadHit = player->m_isUpsideDown && player->destroyFromHitHead();
				bool diesFromHeadHit = isBasicModeHeadHit && !player->isSafeHeadTest();

				if (diesFromHeadHit || (wasOnSlope && isFarPastFloor)) {
					isOutOfBounds = true;
				} else {
					bool isCameraZooming = gameState.m_cameraZoom != gameState.m_targetCameraZoom;
					bool snapsHigher = !player->canStickToGround() && isCameraZooming;
					currentY = portalFloorSnapY;
					if (snapsHigher) currentY += 1.0f;

					bool callsHitGround = (!player->m_isShip && !player->m_isSwing) || yVelocity < 0.0;
					if (isBasicModeHeadHit || callsHitGround) yVelocity = 0.0;

					bool restoresVelocity;
					if (!player->m_isUpsideDown) {
						restoresVelocity = canRestoreVelocity && yVelocity > static_cast<double>(preSnapYVelocity);
					} else {
						restoresVelocity = isShipHolding && portalMovedY < 0.0f;
					}

					if (restoresVelocity) yVelocity = physics::roundVelocity(preSnapYVelocity);
				}
			}
		}

		// out of bounds two ticks in a row kills the player
		if (isOutOfBounds && player->m_isOutOfBounds) return std::nullopt;

		if (predictsStaticSlope) {
			currentY = *predictedSlopeY;
		}
		// [grounded-rest clamp] flat-floor blocks can omit the tiny gravity displacement
		// while SIP's block loop still returns the proposed y. A grounded, non-slope player
		// resting at lastPos.y cannot end below that supporting surface by a sub-unit amount.
		if (player->m_isOnGround && !player->m_isOnSlope && player->m_potentialSlopeMap.empty() &&
			currentY < lastPos.y && lastPos.y - currentY < 0.5f) {
			currentY = lastPos.y;
			yVelocity = 0.0;
		}

		PlayerBlockCollisionState playerState = {
			.m_lastPos = lastPos,
			.m_pos = CCPoint(pos.x, currentY),
			.m_yVelocity = yVelocity,
			.m_lastSnappedBlock = player->m_objectSnappedTo,
			.m_lastSnappedOffsetX = player->m_snapDistance,
		};

		if (!collideWithBlocks(player, playerState, predictsStaticSlope)) return std::nullopt;
		return CollidedYResult{playerState.m_pos.y, yVelocity, slopeContact, slopeIsOnGround, slopeSafeGraze,
			slopeContact && slopePushUp, slopeContact && !slopeDontHitGround && !slopeWrongSide,
			slopeContact && slopeFlying,
			slopeContact && hasSlopeVelocity, slopeVelocity, slopeContact ? slopeObject : nullptr,
			slopeWasOn, slopeLastYVelocity, slopeGroundYVelocity, slopeTickDelta,
			slopeContact && hasSlopeRotation ? slopeRotationTarget : 0.0f};
	}

	std::optional<CollisionPrediction> getCollidedYDisplacement(
		PlayerObject* player, double yDisp, float scaledDt, float physicsDt, float tickPhysicsDt) {
		g_diagnosticPredictionIsPress[player->isPlayer1() ? 0 : 1] = g_diagnosticInputIsPress;
		float xOffset = static_cast<float>(physics::getXDisplacement(player, physicsDt));
		float yOffset = static_cast<float>(yDisp);

		CCPoint lastPos = player->getPosition();
		CCPoint pos = lastPos + CCPoint(xOffset, yOffset);
		double yVelocity = physics::advanceYVelocity(player, player->m_yVelocity, scaledDt, false);

		auto collidedY = getCollidedY(player, lastPos, pos, yVelocity, tickPhysicsDt);
		if (!collidedY) return std::nullopt;

		// this minimizes floating point errors since yDisp is a double but positions are floats
		CollisionPrediction prediction;
		prediction.yDisplacement = (collidedY->y == pos.y) ? yDisp : collidedY->y - lastPos.y;
		if (collidedY->slopeContact) {
			prediction.slopeContact = true;
			prediction.slopeYVelocity = collidedY->yVelocity;
			prediction.slopeHitGround = collidedY->slopeHitGround;
			prediction.slopeOnGround = collidedY->slopeHitGround;
			prediction.slopeIsOnGround = collidedY->slopeIsOnGround;
			prediction.slopeGroundedSinceLastFlip = collidedY->slopeHitGround;
			prediction.slopePushUp = collidedY->slopePushUp;
			prediction.slopeFlying = collidedY->slopeFlying;
			if (collidedY->hasSlopeVelocity) prediction.slopeVelocity = collidedY->slopeVelocity;
			if (collidedY->slopeObject) {
				prediction.slopeID = collidedY->slopeObject->m_uniqueID;
				prediction.slopeAngle = portableGetSlopeAngle(collidedY->slopeObject);
				prediction.slopeFloorTop = portableSlopeFloorTop(collidedY->slopeObject);
				prediction.slopeUphill = collidedY->slopeObject->m_slopeUphill;
				prediction.slopeWasOn = collidedY->slopeWasOn;
				prediction.slopeOn = true;
				prediction.slopeLastYVelocity = collidedY->slopeLastYVelocity;
				prediction.slopeGroundYVelocity = collidedY->slopeGroundYVelocity;
				prediction.slopeTickDelta = collidedY->slopeTickDelta;
				// A zero target is valid (flat slope), so use the slope-contact flag and the
				// angle/other predicted state to distinguish it; all actual contacts set this.
				prediction.hasSlopeRotation = true;
				prediction.slopeRotationTarget = collidedY->slopeRotationTarget;
			}
		}
		prediction.slopeSafeGraze = collidedY->slopeSafeGraze;

		// [ground-velocity boost transition] FUN_1404eb830, called at the end of
		// checkCollisions. This compares the previous tick's m_yVelocityRelated with this
		// tick's predicted m_groundYVelocity and may launch the player by writing
		// m_yVelocity via boostPlayer. It is a velocity transition, not a direct y offset.
		// Guard constants and fVar3 branches were read directly from the program.
		double previousGroundVelocity = player->m_yVelocityRelated;
		double currentGroundVelocity = collidedY->slopeGroundYVelocity;
		if (previousGroundVelocity != 0.0 && player->m_stateBoostY < 1) {
			float groundVelocityFactor = tickPhysicsDt * 4.0f;
			if (!player->m_enableImpulseFix) {
				groundVelocityFactor = player->m_gameLayer->m_isBetweenSteps ? 0.5f : 1.0f;
			}
			if (groundVelocityFactor * 0.5f <
				static_cast<float>(previousGroundVelocity - currentGroundVelocity)) {
				if (!player->m_isUpsideDown) {
					if (previousGroundVelocity > 5.0 && currentGroundVelocity < previousGroundVelocity) {
						double clamped = std::clamp(previousGroundVelocity, -20.0, 20.0);
						if (collidedY->yVelocity <= clamped) {
							prediction.groundBoostYVelocity =
								physics::roundVelocity(static_cast<float>(clamped));
						}
					}
				} else if (previousGroundVelocity < -5.0 &&
					previousGroundVelocity < currentGroundVelocity) {
					double clamped = std::clamp(previousGroundVelocity, -20.0, 20.0);
					if (clamped <= collidedY->yVelocity) {
						prediction.groundBoostYVelocity =
							physics::roundVelocity(static_cast<float>(clamped));
					}
				}
			}
		}
		return prediction;
	}

} // namespace subtickinputs::collisions

class $modify(GJBaseGameLayer) {
	int checkCollisions(PlayerObject* player, float dt, bool ignoreDamage) {
		if (!config::debugModeEnabled || useVanilla())
			return GJBaseGameLayer::checkCollisions(player, dt, ignoreDamage);

		CCPoint lastPos = player->getLastPosition();
		CCPoint pos = player->getPosition();
		auto predictedY = collisions::getCollidedY(
			player, lastPos, pos, player->m_yVelocity, dt * 60.0f);

		int result = GJBaseGameLayer::checkCollisions(player, dt, ignoreDamage);

		float actualY = player->getPositionY();
		if (predictedY && !player->m_isDead && !player->m_wasTeleported && predictedY->y != actualY) {
			int playerNumber = player->isPlayer1() ? 1 : 2;
			log::debug(
				"collision mismatch p{}: gamemode={}, size={}, vehicleSize={}, input={}, predicted y: {}, actual y: {}, pre-collisions y: {}, last tick y: {}, "
				"slopeContact={}, pushUp={}, hitGround={}, flying={}, predictedVel={}",
				playerNumber, collisions::playerGamemode(player), collisions::vehicleSizeName(player),
				player->m_vehicleSize,
				collisions::g_diagnosticPredictionIsPress[player->isPlayer1() ? 0 : 1] ? "press" : "release",
				predictedY->y, actualY, pos.y, lastPos.y, predictedY->slopeContact,
				predictedY->slopePushUp, predictedY->slopeHitGround, predictedY->slopeFlying,
				predictedY->yVelocity);
		}

		return result;
	}
};

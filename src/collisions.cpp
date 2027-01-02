#include "Collisions.hpp"

#include <Geode/modify/GJBaseGameLayer.hpp>
#include <Geode/binding/DashRingObject.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "Config.hpp"
#include "Physics.hpp"
#include "SIPlayerObject.hpp"

using namespace subtickinputs;

namespace subtickinputs::collisions {
	// These two GameObject methods are not exported by the iOS build. The stubs
	// keep the shared source linkable, while the extended slope prediction entry
	// points below are gated on non-Windows builds so those placeholder values
	// are never consumed as real slope geometry.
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
	// [F-block prediction] orientation after an earlier predicted flip this tick.
	static bool predictedUpsideDown(PlayerObject* player, std::optional<bool> override) {
		return override.value_or(player->m_isUpsideDown);
	}
	// [predicted mode portal] helpers for same-tick decisions after a portal changes
	// the gamemode. Without an override they return the live PlayerObject values.
	static thread_local physics::PredictedMode const* g_predictedMode = nullptr;
	static bool predShip(PlayerObject* p) { return g_predictedMode ? g_predictedMode->ship : p->m_isShip; }
	static bool predBird(PlayerObject* p) { return g_predictedMode ? g_predictedMode->bird : p->m_isBird; }
	static bool predBall(PlayerObject* p) { return g_predictedMode ? g_predictedMode->ball : p->m_isBall; }
	static bool predRobot(PlayerObject* p) { return g_predictedMode ? g_predictedMode->robot : p->m_isRobot; }
	static bool predSpider(PlayerObject* p) { return g_predictedMode ? g_predictedMode->spider : p->m_isSpider; }
	static bool predDart(PlayerObject* p) { return g_predictedMode ? g_predictedMode->dart : p->m_isDart; }
	static bool predSwing(PlayerObject* p) { return g_predictedMode ? g_predictedMode->swing : p->m_isSwing; }
	static bool predFlying(PlayerObject* p) {
		return g_predictedMode ? g_predictedMode->isFlying() : p->isFlying();
	}
	static bool predBasic(PlayerObject* p) {
		return g_predictedMode ? g_predictedMode->isBasic() : p->isInBasicMode();
	}
	static bool predNormal(PlayerObject* p) {
		if (!g_predictedMode) return p->isInNormalMode();
		// Verified 2.2091: !isFlying() && !m_isBall && !m_isRobot && !m_isSpider
		return !g_predictedMode->isFlying() && !g_predictedMode->ball &&
			!g_predictedMode->robot && !g_predictedMode->spider;
	}
	static float predVehicleSize(PlayerObject* p) {
		return g_predictedMode ? g_predictedMode->vehicleSize : p->m_vehicleSize;
	}
	// PlayerObject resets cube/vehicle hitboxes to 30, Spider to 27, and Wave to 10.
	// GameObject::getObjectRect applies m_scaleX/Y, which togglePlayerScale sets to
	// m_vehicleSize (1.0 regular, 0.6 mini).
	static CCSize predictedPlayerSize(PlayerObject* p) {
		if (!g_predictedMode) return p->getObjectRect().size;
		float side = g_predictedMode->dart ? 10.0f : (g_predictedMode->spider ? 27.0f : 30.0f);
		side *= g_predictedMode->vehicleSize;
		return CCSize(side, side);
	}
	struct PredictedModeScope {
		physics::PredictedMode const* previous;
		explicit PredictedModeScope(physics::PredictedMode const* mode) : previous(g_predictedMode) {
			g_predictedMode = mode;
		}
		~PredictedModeScope() { g_predictedMode = previous; }
		PredictedModeScope(PredictedModeScope const&) = delete;
		PredictedModeScope& operator=(PredictedModeScope const&) = delete;
	};
	static bool g_diagnosticInputIsPress = true;
	// A mismatch is logged from checkCollisions, after processInputs may already have handled
	// more events. Keep the event kind that produced each player's last prediction separately.
	static bool g_diagnosticPredictionIsPress[2] = {true, true};

	void setDiagnosticInputIsPress(bool isPress) {
		g_diagnosticInputIsPress = isPress;
	}

	// GameObject::getObjectRect, but for a given position
	static CCRect getPlayerRect(PlayerObject* player, const CCPoint& pos) {
		CCSize size = predictedPlayerSize(player);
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

		// [F-block prediction] gravity orientation and velocity carried across the ordered
		// solid-block sequence. A head hit can flip gravity for every later candidate.
		bool m_isUpsideDown = false;
		bool m_gravityFlipped = false;
		// [didHitHead prediction] outputs from the head-hit state mutations.
		bool m_didHitHead = false;
		bool m_isJumping = false;
		bool m_onGround = true;
		bool m_canJumpCleared = false;
		bool m_jumpFlagsCleared = false;
		// collidedWithObjectInternal's moving-object relative velocity, written to
		// PlayerObject::m_groundYVelocity for the next tick's boost transition.
		bool m_hasBlockGroundYVelocity = false;
		double m_blockGroundYVelocity = 0.0;
		// live m_groundYVelocity entering the ordered solid-block pass, updated as
		// moving blocks transfer velocity to the player.
		double m_groundYVelocity = 0.0;
		// last solid block that snapped the player during this pass
		GameObject* m_touchedBlock = nullptr;
		// platformer horizontal velocity at prediction time. Side collisions call the
		// equivalent of updateCollideLeft/Right and zero this velocity.
		double m_platformerXVelocity = 0.0;
		bool m_platformerXVelocityChanged = false;
		// [non-solid effect outcomes] predicted from GD's ordered collisionCheckObjects.
		bool m_touchedHazard = false;
		int m_hazardID = 0;
		bool m_hazardWouldDestroy = false;
		bool m_hazardWouldDamage = false;
		bool m_hazardDamageIgnored = false;
		bool m_activatedEffectIgnored = false;
		bool m_unsupportedEffect = false;
		int m_unsupportedEffectID = 0;
		int m_unsupportedEffectType = 0;
		// [ring/pad prediction] outcome of the common propellPlayer path.
		bool m_effectVelocitySet = false;
		double m_effectYVelocity = 0.0;
		bool m_effectGravityFlip = false;
		bool m_effectUpsideDown = false;
		bool m_effectJumpStarted = false;
		bool m_effectOnGround = true;
		bool m_effectCanJumpCleared = false;
		int m_effectObjectID = 0;
		bool m_effectDashActive = false;
		double m_effectDashX = 0.0;
		double m_effectDashY = 0.0;
		double m_effectDashAngle = 0.0;
		double m_effectDashStartTime = 0.0;
		int m_effectDashRingID = 0;
		bool m_effectModeChanged = false;
		physics::PredictedMode m_effectMode;
		bool m_effectTeleport = false;
		double m_effectTeleportX = 0.0;
		double m_effectTeleportY = 0.0;
		int m_effectTeleportObjectID = 0;
		bool m_touchedRing = false;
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
		bool isMini = predVehicleSize(player) != 1.0f;
		bool usesMiniJumpUpOneX = isMini && (speed == 0.9f || speed == 1.1f || speed == 1.3f);
		if (usesMiniJumpUpOneX) jumpUpOneX = 90.0f;

		CCPoint lastSnappedPos = lastSnappedBlock->getRealPosition();
		CCPoint blockPos = block->getRealPosition();

		auto blockIsWhereJumpLands = [&](float jumpX, float jumpY) {
			return std::abs(blockPos.x - (lastSnappedPos.x + jumpX)) <= tolerance &&
				std::abs(blockPos.y - (lastSnappedPos.y + jumpY)) <= tolerance;
		};

		int flipMod = playerState.m_isUpsideDown ? -1 : 1;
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
	// Compute the delta of one normal (type 0) command, including the post-step
	// lock-to-player/camera overrides from prepareMoveActions.
	static std::optional<CCPoint> predictNormalCommandDelta(
		GJEffectManager* manager, GroupCommandObject2 const& command, float physicsDt) {
		if (command.m_commandType != 0) return std::nullopt;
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
		const auto readManagerFloat = [&](std::size_t offset) {
			float value = 0.0f;
			std::memcpy(&value, reinterpret_cast<std::byte*>(manager) + offset, sizeof(value));
			return value;
		};
		if (command.m_lockToPlayerX) {
			dx = static_cast<double>(readManagerFloat(0x808)) * command.m_moveModX;
		} else if (command.m_lockToCameraX) {
			dx = static_cast<double>(readManagerFloat(0x810)) * command.m_moveModX;
		}
		if (command.m_lockToPlayerY) {
			dy = static_cast<double>(readManagerFloat(0x80c)) * command.m_moveModY;
		} else if (command.m_lockToCameraY) {
			dy = static_cast<double>(readManagerFloat(0x814)) * command.m_moveModY;
		}
		return CCPoint(static_cast<float>(dx), static_cast<float>(dy));
	}

	// Centre group's first object. processFollowActions uses one main object of the
	// centre group to derive the follow delta, then applies it to every target object.
	static GameObject* getFollowCenterObject(GJBaseGameLayer* layer, int centerID) {
		if (!layer || centerID <= 0) return nullptr;
		auto* group = layer->getGroup(centerID);
		if (!group || group->count() == 0) return nullptr;
		return static_cast<GameObject*>(group->objectAtIndex(0));
	}

	static std::optional<CCPoint> predictObjectDelta(
		GJEffectManager* manager, GJBaseGameLayer* layer, GameObject* object, float physicsDt,
		int depth = 0);

	// Type-1 rotate commands are applied as affine transforms around the center group.
	// This slice predicts the next eased rotation delta from a stepped command copy and
	// translates the target's origin around that center. It deliberately declines
	// multiple/chained rotate commands because those require ordered affine geometry.
	static std::optional<CCPoint> predictSingleRotateDelta(
		GJEffectManager* manager, GJBaseGameLayer* layer, GroupCommandObject2 const& command,
		GameObject* object, float physicsDt, int depth) {
		if (!layer || !object || command.m_commandType != 1 || depth > 8) return std::nullopt;
		GameObject* center = getFollowCenterObject(layer, command.m_centerGroupID);
		if (!center || center == object) return std::nullopt;
		static_assert(sizeof(GroupCommandObject2) == 0x208);
		alignas(8) std::array<std::byte, sizeof(GroupCommandObject2)> copy;
		std::memcpy(copy.data(), &command, sizeof(copy));
		// updateAction(type3) accumulates this step's change into delta at +0x98.
		double zero = 0.0;
		std::memcpy(copy.data() + 0x98, &zero, sizeof(zero));
		using StepFunction = void(__fastcall*)(void*, float);
		auto* step = reinterpret_cast<StepFunction>(
			reinterpret_cast<std::byte*>(geode::base::get()) + 0x361db0);
		step(copy.data(), physicsDt / 60.0f);
		double rotationDeltaDegrees;
		std::memcpy(&rotationDeltaDegrees, copy.data() + 0x98, sizeof(rotationDeltaDegrees));
		if (!std::isfinite(rotationDeltaDegrees)) return std::nullopt;
		if (rotationDeltaDegrees == 0.0) return CCPoint(0.0f, 0.0f);

		// Affine rotation of the target origin around the center primitive.
		double pivotX = center->getPositionX();
		double pivotY = center->getPositionY();
		// A rotating target around a moving center must use the center's predicted
		// current-tick position as the affine pivot. A missing center movement is
		// treated as zero only when no active command targets the center group.
		bool centerHasCommand = false;
		if (center->m_groups) {
			for (const auto& candidate : manager->m_groupCommandVector) {
				if (candidate.m_finished || candidate.m_disabled) continue;
				for (int i = 0; i < center->m_groupCount; ++i) {
					if ((*center->m_groups)[i] == candidate.m_targetGroupID) {
						centerHasCommand = true;
						break;
					}
				}
				if (centerHasCommand) break;
			}
		}
		if (centerHasCommand) {
			auto centerDelta = predictObjectDelta(manager, layer, center, physicsDt, depth + 1);
			if (!centerDelta) return std::nullopt;
			pivotX += centerDelta->x;
			pivotY += centerDelta->y;
		}
		double dx = static_cast<double>(object->getPositionX()) - pivotX;
		double dy = static_cast<double>(object->getPositionY()) - pivotY;
		double radians = rotationDeltaDegrees * 0.017453292519943295;
		double c = std::cos(radians);
		double s = std::sin(radians);
		double newDx = dx * c - dy * s;
		double newDy = dx * s + dy * c;
		return CCPoint(static_cast<float>(newDx - dx), static_cast<float>(newDy - dy));
	}

	// Predicted movement of a group target for normal move commands and follow-player
	// commands. Follow-player nodes read the centre group's movement recorded earlier
	// in the same tick and scale it by followModX/Y. Chained follow commands are
	// resolved recursively; depth limits protect against cycles/self-follow.
	static std::optional<CCPoint> predictObjectDelta(
		GJEffectManager* manager, GJBaseGameLayer* layer, GameObject* object, float physicsDt,
		int depth) {
		if (!manager || !object || !object->m_groups) return std::nullopt;
		if (depth > 8) return std::nullopt;
		double totalX = 0.0, totalY = 0.0;
		bool found = false;
		bool foundRotation = false;
		int rotationCenterID = 0;
		for (const auto& command : manager->m_groupCommandVector) {
			if (command.m_finished || command.m_disabled) continue;
			bool targets = false;
			for (int i = 0; i < object->m_groupCount; ++i) {
				if ((*object->m_groups)[i] == command.m_targetGroupID) { targets = true; break; }
			}
			if (!targets) continue;
			if (command.m_commandType == 0) {
				if (foundRotation) return std::nullopt;
				auto delta = predictNormalCommandDelta(manager, command, physicsDt);
				if (!delta) return std::nullopt;
				totalX += delta->x; totalY += delta->y; found = true;
			} else if (command.m_commandType == 2) {
				if (foundRotation) return std::nullopt;
				GameObject* center = getFollowCenterObject(layer, command.m_centerGroupID);
				if (!center) return std::nullopt;
				auto centerDelta = predictObjectDelta(manager, layer, center, physicsDt, depth + 1);
				if (!centerDelta) return std::nullopt;
				totalX += static_cast<double>(centerDelta->x) * command.m_followXMod;
				totalY += static_cast<double>(centerDelta->y) * command.m_followYMod;
				found = true;
			} else if (command.m_commandType == 1) {
				// Rotations around the same pivot compose additively and therefore
				// commute; accumulate all of them in command order. Different pivots
				// require ordered affine geometry (translation then rotation) which is
				// not represented by this translation-only slice.
				if (found && !foundRotation) return std::nullopt;
				if (foundRotation && rotationCenterID != command.m_centerGroupID) return std::nullopt;
				auto rotated = predictSingleRotateDelta(manager, layer, command, object, physicsDt, depth);
				if (!rotated) return std::nullopt;
				totalX += rotated->x; totalY += rotated->y;
				found = true;
				foundRotation = true;
				rotationCenterID = command.m_centerGroupID;
			} else {
				return std::nullopt;
			}
		}
		if (!found) return std::nullopt;
		return CCPoint(static_cast<float>(totalX), static_cast<float>(totalY));
	}

	// [moving-slope prediction] predicted object delta for normal move commands and
	// follow-player commands, shared by slope/block and moving-ground prediction.
	std::optional<CCPoint> getPredictedObjectDelta(
		GJEffectManager* manager, GJBaseGameLayer* layer, GameObject* object, float physicsDt) {
		return predictObjectDelta(manager, layer, object, physicsDt);
	}

	// Upper bound for how far a normal, unlocked object can move on this tick. Used only
	// to widen the collision candidate query so an object moving into the player from
	// outside the player's rectangle is still considered.
	static CCPoint getMoveQueryMargin(GJEffectManager* manager, float physicsDt) {
		if (!manager || physicsDt <= 0.0f) return CCPoint(0.0f, 0.0f);
		double marginX = 0.0;
		double marginY = 0.0;
		for (const auto& command : manager->m_groupCommandVector) {
			if (command.m_finished || command.m_disabled) continue;
			if (command.m_commandType == 5) {
				// Type 5 is a keyframe command. Its normal-move delta fields are not the
				// translation: prepareMoveActions integrates per-keyframe positionDelta
				// values. The sum of absolute keyframe deltas is a conservative bound on
				// how far the object can travel over the remaining command (including the
				// current tick), so it must be included in the swept collision query.
				double dx = 0.0;
				double dy = 0.0;
				for (const auto& keyframe : command.m_keyframes) {
					dx += std::abs(static_cast<double>(keyframe.m_positionDelta.x));
					dy += std::abs(static_cast<double>(keyframe.m_positionDelta.y));
				}
				const auto readKeyframeManagerFloat = [&](std::size_t offset) {
					float value = 0.0f;
					std::memcpy(&value, reinterpret_cast<std::byte*>(manager) + offset, sizeof(value));
					return value;
				};
				if (command.m_lockToPlayerX) {
					dx = static_cast<double>(readKeyframeManagerFloat(0x808)) * command.m_moveModX;
				} else if (command.m_lockToCameraX) {
					dx = static_cast<double>(readKeyframeManagerFloat(0x810)) * command.m_moveModX;
				}
				if (command.m_lockToPlayerY) {
					dy = static_cast<double>(readKeyframeManagerFloat(0x80c)) * command.m_moveModY;
				} else if (command.m_lockToCameraY) {
					dy = static_cast<double>(readKeyframeManagerFloat(0x814)) * command.m_moveModY;
				}
				marginX += std::abs(dx);
				marginY += std::abs(dy);
				continue;
			}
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
			// GJEffectManager::prepareMoveActions overwrites these raw post-step deltas
			// for lock-to-player/camera commands, using the manager's own per-tick move
			// inputs at +0x808/+0x80c (player) and +0x810/+0x814 (camera), multiplied by
			// the command's moveMod. Query with the final effective movement, not the
			// pre-override raw command delta. These four fields are raw offsets because
			// they are not exposed in the 2.2091 generated binding.
			const auto readManagerFloat = [&](std::size_t offset) {
				float value = 0.0f;
				std::memcpy(&value, reinterpret_cast<std::byte*>(manager) + offset, sizeof(value));
				return value;
			};
			if (command.m_lockToPlayerX) {
				dx = static_cast<double>(readManagerFloat(0x808)) * command.m_moveModX;
			} else if (command.m_lockToCameraX) {
				dx = static_cast<double>(readManagerFloat(0x810)) * command.m_moveModX;
			}
			if (command.m_lockToPlayerY) {
				dy = static_cast<double>(readManagerFloat(0x80c)) * command.m_moveModY;
			} else if (command.m_lockToCameraY) {
				dy = static_cast<double>(readManagerFloat(0x814)) * command.m_moveModY;
			}
			marginX += std::abs(dx);
			marginY += std::abs(dy);
		}
		return CCPoint(static_cast<float>(marginX), static_cast<float>(marginY));
	}
	#endif

	static std::optional<CCPoint> getPredictedSlopeDelta(
		PlayerObject* player, GameObject* slope, float physicsDt) {
		if (physicsDt <= 0.0f) return std::nullopt;
		#ifdef GEODE_IS_WINDOWS
		if (auto* layer = player->m_gameLayer) {
			if (auto* manager = layer->m_effectManager) {
		if (auto predicted = getPredictedObjectDelta(manager, player->m_gameLayer, slope, physicsDt)) {
					// collidedWithSlopeInternal swaps the world delta components for sideways.
					return player->m_isSideways ? CCPoint(predicted->y, predicted->x) : *predicted;
				}
			}
		}
		#else
		(void) player;
		#endif
		CCPoint real = slope->getRealPosition();
		const CCPoint& last = slope->getLastPosition();
		if (real.x == last.x && real.y == last.y) return CCPoint(0.0f, 0.0f);
		// Inside handleRotatedCollisionInternal the object has been rotated, while
		// collidedWithSlopeInternal explicitly swaps the two world-delta components.
		if (player->m_isSideways) return CCPoint(real.y - last.y, real.x - last.x);
		return std::nullopt;
	}

	// [slope prediction] a slope approached from its correct-gravity side
	// (case1) by an upright or upside-down Cube/Robot.
	static bool isHoldingJump(PlayerObject* player) {
		// m_jumpBuffered is a different state and can stay set after a release. The verified
		// 2.2091 binding exposes buttonDown(), which reads the actual held-button map.
		return player->buttonDown(PlayerButton::Jump);
	}

	// [ring prediction] ringJump's eligibility gates before it takes the ring.
	// 0x991 = m_canRingJump, 0x992 = m_holdingJumpReleaseDelayed on the 2.2091
	// Windows layout (confirmed from FUN_1404f6f50). Other platforms keep the
	// held-button approximation because those raw offsets are layout-specific.
	static bool canPredictRingActivation(PlayerObject* player, GameObject* ring) {
		if (player->m_isDead || player->m_isDashing || player->m_touchedRing) return false;
		if (player->m_usedRings.find(ring->m_uniqueID) != player->m_usedRings.end()) return false;
		#ifdef GEODE_IS_WINDOWS
		auto const* raw = reinterpret_cast<unsigned char const*>(player);
		// Decompiled ringJump entry: 0x991 m_canRingJump and 0x992 holdingJumpReleaseDelayed
		// must be set; the ordinary-ring touched gate at 0x993 must be clear before dispatch.
		if (!raw[0x991] || !raw[0x992] || raw[0x993]) return false;
		#else
		if (!isHoldingJump(player)) return false;
		#endif
		return true;
	}

	// collisionCheckObjects's non-solid contact prelude. Rect-only candidates can include
	// objects outside a circular pad/ring; reject those before applying an effect.
	static bool effectContactMatches(PlayerObject* player, GameObject* object) {
		if (!player->m_gameLayer) return false;
		if (object->m_objectRadius > 0.0f &&
			!player->m_gameLayer->playerCircleCollision(player, object)) return false;
		return player->m_gameLayer->canTouchObject(object);
	}

	static CCPoint rotateSidewaysPoint(const CCPoint& point, const CCPoint& pivot);
	static CCRect rotateSidewaysRect(const CCRect& rect, const CCPoint& pivot);

	// [spider orb/pad] Spider ray from spiderTestJumpInternal for both gravity
	// orientations, Sideways's horizontal axis, platformer and free mode. Sideways
	// slope landing uses read-only rotated shadow geometry.
	static std::optional<CCPoint> predictClassicSpiderJump(
		PlayerObject* player, bool upsideDownOverride, bool isRetry = false) {
#ifndef GEODE_IS_WINDOWS
		(void)player;
		(void)upsideDownOverride;
		(void)isRetry;
		return std::nullopt;
#endif
		if (!player || !player->m_gameLayer || player->m_isDead || player->m_isLocked) return std::nullopt;

		auto* layer = player->m_gameLayer;
		bool upsideDown = upsideDownOverride;
#ifdef GEODE_IS_WINDOWS
		// Third native early-return byte in spiderTestJumpInternal (the first two are
		// covered by the bound m_isDead / m_isLocked checks above). The generated 2.2091
		// binding doesn't expose a name for this flag, so read the verified layout byte.
		if (*reinterpret_cast<const unsigned char*>(
			reinterpret_cast<const std::byte*>(player) + 0x7e9) != 0) return std::nullopt;
#endif
		bool sideways = player->m_isSideways;
		bool platformer = player->m_isPlatformer;
		bool freeMode = layer->m_gameState.m_isFreeMode;
		bool notAffected = sideways || freeMode || player->isInBasicMode();
		CCPoint playerPos = player->getPosition();
		CCRect playerRect = getPlayerRect(player, player->getPosition());
		// Read-only equivalent of rotating candidates around the player for Sideways.
		auto rayRect = [&](GameObject* object) -> CCRect {
			CCRect rect = object->getObjectRect();
			if (sideways && object->getType() == GameObjectType::Slope) {
				return rotateSidewaysRect(rect, playerPos);
			}
			// Non-slope objects are not individually rotated by the spider ray in the
			// classic handler; only slope objects pass through rotateGameplayObject.
			return rect;
		};
		CCRect solidCheck = playerRect;

		constexpr float limit = 100.0f * 30.0f;
		float minTeleport = 0.0f;
		float maxTeleport = 0.0f;
		if (sideways) {
			maxTeleport = playerPos.x + limit;
			minTeleport = std::max(0.0f, playerPos.x - limit);
		} else if (notAffected) {
			minTeleport = std::max(90.0f, playerPos.y - limit);
			maxTeleport = playerPos.y + limit;
		} else {
			minTeleport = layer->getMinPortalY();
			maxTeleport = layer->getMaxPortalY();
		}
		constexpr float tolerance = 2.0f;
		if (!upsideDown) {
			if (!sideways) {
				float topEdge = solidCheck.origin.y + solidCheck.size.height - tolerance;
				solidCheck.origin.y = topEdge;
				solidCheck.size.height = maxTeleport - topEdge;
			} else {
				float rightEdge = solidCheck.origin.x + solidCheck.size.width - tolerance;
				solidCheck.origin.x = rightEdge;
				solidCheck.size.width = maxTeleport - rightEdge;
			}
		} else {
			if (!sideways) {
				float bottomEdge = solidCheck.origin.y;
				solidCheck.origin.y = minTeleport;
				solidCheck.size.height = (bottomEdge - minTeleport) + tolerance;
			} else {
				float leftEdge = solidCheck.origin.x;
				solidCheck.origin.x = minTeleport;
				solidCheck.size.width = (leftEdge - minTeleport) + tolerance;
			}
		}
		if ((!sideways && solidCheck.size.height <= 0.0f) ||
			(sideways && solidCheck.size.width <= 0.0f)) return std::nullopt;

		CCRect hazardRect = solidCheck;
		if (!sideways) {
			hazardRect.size.width = playerRect.size.width;
			hazardRect.origin.x = playerRect.origin.x;
		} else {
			hazardRect.size.height = playerRect.size.height;
			hazardRect.origin.y = playerRect.origin.y;
		}
		CCRect extraCheck = hazardRect;
		if (!sideways) extraCheck.size.width += 4.0f;
		else extraCheck.size.height += 4.0f;

		float hazardWidth = player->getScale() * 8.0f;
		if (!sideways) {
			hazardRect.size.width = hazardWidth;
			hazardRect.origin.x += (solidCheck.size.width - hazardWidth) * 0.5f;
		} else {
			hazardRect.size.height = hazardWidth;
			hazardRect.origin.y += (solidCheck.size.height - hazardWidth) * 0.5f;
		}

		if (platformer) {
			if (!sideways) {
				solidCheck.size.width -= 2.0f;
				solidCheck.origin.x += 1.0f;
			} else {
				solidCheck.size.height -= 2.0f;
				solidCheck.origin.y += 1.0f;
			}
		} else if (!sideways) {
			solidCheck.size.width = (playerRect.size.width * 0.5f) + 1.0f;
			solidCheck.origin.x = !player->m_isGoingLeft
				? playerRect.origin.x + (playerRect.size.width * 0.5f)
				: playerRect.origin.x - (playerRect.size.width * 0.5f) - 1.0f;
		} else {
			solidCheck.size.height = (playerRect.size.height * 0.5f) + 1.0f;
			solidCheck.origin.y = !player->m_isGoingLeft
				? playerRect.origin.y + (playerRect.size.height * 0.5f)
				: playerRect.origin.y - (playerRect.size.height * 0.5f) - 1.0f;
		}

		auto* damagingRaw = layer->damagingObjectsInRect(hazardRect, true);
		if (!damagingRaw) return std::nullopt;
		auto* objects = layer->staticObjectsInRect(solidCheck, true);
		if (!objects) return std::nullopt;
		bool onlyFoundDamaging = objects->count() == 0 && damagingRaw->count() != 0;
		if (onlyFoundDamaging || isRetry) {
			isRetry = true;
			objects = layer->staticObjectsInRect(extraCheck, true);
			if (!objects) return std::nullopt;
		}

		std::vector<GameObject*> candidates;
		candidates.reserve(objects->count());
		for (unsigned int i = 0; i < objects->count(); ++i) {
			auto* object = static_cast<GameObject*>(objects->objectAtIndex(i));
			if (!object) continue;
			candidates.push_back(object);
		}
		std::vector<GameObject*> hazards;
		hazards.reserve(damagingRaw->count());
		for (unsigned int i = 0; i < damagingRaw->count(); ++i) {
			auto* object = static_cast<GameObject*>(damagingRaw->objectAtIndex(i));
			if (object) hazards.push_back(object);
		}

		// boxCompMin / boxCompMax on the active travel axis.
		auto compareNearest = [&](GameObject* a, GameObject* b) {
			CCRect ar = a->getObjectRect();
			CCRect br = b->getObjectRect();
			float ak;
			float bk;
			if (!sideways) {
				ak = upsideDown ? ar.getMaxY() : ar.getMinY();
				bk = upsideDown ? br.getMaxY() : br.getMinY();
			} else {
				ak = upsideDown ? ar.getMaxX() : ar.getMinX();
				bk = upsideDown ? br.getMaxX() : br.getMinX();
			}
			if (ak != bk) return upsideDown ? ak > bk : ak < bk;
			return a->m_uniqueID < b->m_uniqueID;
		};
		std::stable_sort(candidates.begin(), candidates.end(), compareNearest);
		std::stable_sort(hazards.begin(), hazards.end(), compareNearest);

		float playerCoord = sideways ? playerPos.x : playerPos.y;
		float halfHeight = playerRect.size.height * 0.5f;
		float halfWidth = playerRect.size.width * 0.5f;
		float prevLandY = 0.0f;
		float landY = 0.0f;
		int ii = 0;
		if (onlyFoundDamaging) {
			if (hazards.empty()) return std::nullopt;
			CCPoint hp = hazards[0]->getRealPosition();
			landY = sideways ? hp.x : hp.y;
		} else {
			for (; ii < static_cast<int>(candidates.size()); ++ii) {
				auto* object = candidates[ii];
				CCRect rect = rayRect(object);
				bool checkingSlope = false;
				if (!upsideDown) landY = sideways ? rect.getMinX() - halfWidth : rect.getMinY() - halfHeight;
				else landY = sideways ? rect.getMaxX() + halfWidth : rect.getMaxY() + halfHeight;
				if (object->getType() == GameObjectType::Slope) {
					bool floorTopAfterRotation = sideways
						? !portableSlopeFloorTop(object)
						: portableSlopeFloorTop(object);
					if (upsideDown != floorTopAfterRotation) {
						checkingSlope = true;
						if (!sideways) {
							float slopeY = static_cast<float>(object->slopeYPos(player->getPositionX()));
							CCPoint slopePos = object->getRealPosition();
							landY = (slopePos.y + slopeY - slopePos.y) +
								(halfHeight * -player->flipMod());
						} else {
							// Read-only equivalent of m_isSideways's rotated slope surface.
							// Quarter-turn the original diagonal surface around the player,
							// interpolate it at the rotated frame's player X, then add the
							// orientation-dependent half-width landing offset.
							CCRect originalRect = object->getObjectRect();
							CCPoint originalStart(originalRect.getMinX(),
								object->m_slopeUphill ? originalRect.getMinY() : originalRect.getMaxY());
							CCPoint originalEnd(originalRect.getMaxX(),
								object->m_slopeUphill ? originalRect.getMaxY() : originalRect.getMinY());
							CCPoint rotatedStart = rotateSidewaysPoint(originalStart, playerPos);
							CCPoint rotatedEnd = rotateSidewaysPoint(originalEnd, playerPos);
							float dx = rotatedEnd.x - rotatedStart.x;
							if (std::abs(dx) < 1e-6f) return std::nullopt;
							float surfaceY = rotatedStart.y +
								(playerPos.x - rotatedStart.x) * (rotatedEnd.y - rotatedStart.y) / dx;
							landY = surfaceY + (halfWidth * -player->flipMod());
						}
					}
				}
				if ((!upsideDown && landY < playerCoord - 10.0f) ||
					(upsideDown && landY > playerCoord + 10.0f)) continue;
				if (platformer && !checkingSlope) break;
				if (!platformer) {
					float aheadEdge = !sideways
						? (!player->m_isGoingLeft ? rect.getMinX() : rect.getMaxX())
						: (!player->m_isGoingLeft ? rect.getMinY() : rect.getMaxY());
					float aheadCoord = !sideways ? playerPos.x : playerPos.y;
					if (!player->m_isGoingLeft ? aheadEdge <= aheadCoord : aheadEdge >= aheadCoord) break;
				}
				bool hit = false;
				for (int j = 0; j < static_cast<int>(candidates.size()); ++j) {
					if (j == ii) continue;
					auto* other = candidates[j];
					CCRect testPlayer = playerRect;
					if (!sideways) testPlayer.origin.y = landY - halfHeight;
					else testPlayer.origin.x = landY - halfWidth;
					CCRect otherRect = rayRect(other);
					if (!checkingSlope) {
						if (!sideways) {
							otherRect.size.height -= 4.0f;
							otherRect.origin.y += 2.0f;
						} else {
							otherRect.size.width -= 4.0f;
							otherRect.origin.x += 2.0f;
						}
					}
					if (otherRect.intersectsRect(testPlayer)) {
						if (checkingSlope) {
							if (prevLandY != 0.0f) {
								landY = !upsideDown ? std::min(landY, prevLandY) : std::max(landY, prevLandY);
							}
						} else {
							landY = prevLandY;
						}
						hit = true;
						prevLandY = landY;
						break;
					}
				}
				if (!hit) break;
			}
			if (ii >= static_cast<int>(candidates.size())) landY = 0.0f;
		}

		if (!platformer || prevLandY == 0.0f) {
			if (landY == 0.0f) {
				float sizeAlongAxis = sideways ? playerRect.size.width : playerRect.size.height;
				landY = upsideDown ? minTeleport + sizeAlongAxis * 0.5f : maxTeleport - sizeAlongAxis * 0.5f;
			}
		} else {
			bool prevIsCloser = upsideDown ? prevLandY > landY : prevLandY < landY;
			if (prevIsCloser || landY == 0.0f) landY = prevLandY;
		}
		if (landY == 0.0f) return std::nullopt;

		if (!onlyFoundDamaging && !hazards.empty()) {
			CCPoint nearestPos = hazards[0]->getRealPosition();
			float nearestHazardY = sideways ? nearestPos.x : nearestPos.y;
			if ((!upsideDown && nearestHazardY < landY) ||
				(upsideDown && nearestHazardY > landY)) {
				if (!isRetry) return predictClassicSpiderJump(player, upsideDownOverride, true);
				landY = nearestHazardY;
			}
		}

		CCPoint destination = playerPos;
		if (!sideways) destination.y = landY;
		else destination.x = landY;
		return destination;
	}

	static char const* playerGamemode(PlayerObject* player) {
		if (predBall(player)) return "ball";
		if (predDart(player)) return "wave";
		if (predSpider(player)) return "spider";
		if (predRobot(player)) return "robot";
		if (predShip(player)) return "ship";
		if (predBird(player)) return "ufo";
		if (predSwing(player)) return "swing";
		if (player->m_isPlatformer) return "platformer";
		return "cube";
	}

	static char const* vehicleSizeName(PlayerObject* player) {
		return predVehicleSize(player) < 1.0f ? "mini" : "normal";
	}

	static void logSlopeFallback(PlayerObject* player, char const* reason, GameObject* slope = nullptr) {
		if (!config::debugModeEnabled) return;
		log::debug("slope prediction fallback p{}: gamemode={}, level={}, size={}, vehicleSize={}, input={}, reason={}, slope={}, onSlope={}, wasOnSlope={}, "
			"upsideDown={}, flying={}, ball={}, spider={}, holdingJump={}",
			player->isPlayer1() ? 1 : 2, playerGamemode(player), player->m_isPlatformer ? "platformer" : "classic",
			vehicleSizeName(player), predVehicleSize(player),
			g_diagnosticInputIsPress ? "press" : "release",
			reason, slope ? slope->m_uniqueID : 0, player->m_isOnSlope,
			player->m_wasOnSlope, player->m_isUpsideDown, predFlying(player), predBall(player), predSpider(player),
			isHoldingJump(player));
	}

	static bool isPredictableSurfaceSlope(
		PlayerObject* player, GameObject* slope, std::optional<bool> upsideDownOverride = std::nullopt) {
#ifndef GEODE_IS_WINDOWS
		// Keep non-Windows builds on the conservative uncollided path instead of
		// relying on iOS's placeholder slope helpers or unvalidated geometry.
		return false;
#endif
		if (!slope || slope->getType() != GameObjectType::Slope) return false;
		if (!predBasic(player) && !predFlying(player) && !predBall(player) &&
			!predSpider(player)) return false;
		if (slope->getGroupDisabled()) return false;
		if (predictedUpsideDown(player, upsideDownOverride) != portableSlopeFloorTop(slope)) return false;
		return true;
	}

	// [static-slope prediction] already-riding maintained slope contact.
	static bool canPredictStaticCurrentSlope(PlayerObject* player) {
		return player->m_isOnSlope && isPredictableSurfaceSlope(player, player->m_currentSlope);
	}

	// collidedWithSlopeInternal uses velocity sign in platformer because m_isGoingLeft is input based.
	static bool isMovingLeftForSlope(PlayerObject* player) {
		return player->m_isPlatformer ? player->m_platformerXVelocity < 0.0f : player->m_isGoingLeft;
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
		bool& outWrongSide, bool& outKnockDown, bool& outWouldDestroy,
		bool& outWouldDamage, bool& outDamageIgnored, float sidewaysRotationDeltaY = 0.0f,
		std::optional<bool> upsideDownOverride = std::nullopt,
		PredictedPlayerFlags const* predictedFlags = nullptr) {
#ifndef GEODE_IS_WINDOWS
		// Extended slope surface prediction depends on platform-specific slope
		// helpers/layout; fall back before any placeholder iOS values are used.
		return std::nullopt;
#endif
		const bool predUpsideDown = predictedUpsideDown(player, upsideDownOverride);
		const bool predictedHoldingJump = predictedFlags ? predictedFlags->holdingJump : isHoldingJump(player);
		outContact = false;
		outSafeGraze = false;
		outPushUp = false;
		outDontHitGround = false;
		outFlying = predFlying(player);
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
		outWouldDestroy = false;
		outWouldDamage = false;
		outDamageIgnored = false;
		if (!predBasic(player) && !outFlying && !predBall(player) && !predSpider(player)) {
			logSlopeFallback(player, "unsupported-mode");
			return std::nullopt;
		}

		if (player->m_isOnSlope && canPredictStaticCurrentSlope(player)) {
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
			float slopeTolerance = slopeIntersection && !player->m_isPlatformer ? 20.0f * player->getScale() : 0.0f;
			auto surfaceY = getStaticSlopeY(
				player, slope, proposedPos, *delta, &slopeWasMax, &slopeWasMin, slopeTolerance);
			if (!surfaceY) {
				logSlopeFallback(player, "on-slope-no-surface", slope);
				return std::nullopt;
			}
			bool slidingDown = !slope->m_slopeUphill;
			if (isMovingLeftForSlope(player)) slidingDown = !slidingDown;
		if (predUpsideDown != player->m_isSideways) slidingDown = !slidingDown;
			bool backwardsRamp = false;
			double tickDt = physicsDt / 60.0;
			double playerDeltaX = player->m_playerSpeed * player->m_speedMultiplier * tickDt;
			if (delta->x > playerDeltaX) {
				backwardsRamp = (!predUpsideDown && slidingDown) ||
					(predUpsideDown && !slidingDown);
				slidingDown = !slidingDown;
			}
			auto* fields = static_cast<SIPlayerObject*>(player)->m_fields.operator->();
		if (fields->m_predSlopeValid && player->m_wasOnSlope) {
			float slopeYPosAdjusted = *surfaceY - sidewaysRotationDeltaY;
			bool isInvalidPos = fields->m_predLastSlopeYPos == *surfaceY ||
				(player->m_isSideways && fields->m_predLastSlopeYPosRotated == slopeYPosAdjusted);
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
				float playerFeet = !predUpsideDown ? (proposedPos.y - playerH) - stickiness :
					(proposedPos.y + playerH) + stickiness;
				if (!predUpsideDown && slopeRect.getMaxY() < playerFeet) {
					outContact = false; outSlope = nullptr; return std::optional<float>(proposedPos.y);
				}
				if (predUpsideDown && slopeRect.origin.y > playerFeet) {
					outContact = false; outSlope = nullptr; return std::optional<float>(proposedPos.y);
				}
			}
			bool touchingNormally = predUpsideDown ? proposedPos.y > *surfaceY :
				proposedPos.y < *surfaceY;
			if (!touchingNormally || slidingDown && predDart(player) && predictedHoldingJump &&
				portableSlopeFloorTop(slope) == predUpsideDown) {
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
			if (player->m_isSideways) {
				// observed while the object is transiently rotated: compare in the same
				// swapped numeric-frame convention stored in m_predSlopeTickDelta.
				slopeObservedDelta = CCPoint(slopeObservedDelta.y, slopeObservedDelta.x);
			}
			bool saved = fields->m_predSlopeValid && fields->m_predSlopeOn && player->m_wasOnSlope &&
				fields->m_predSlopeWasOn == player->m_wasOnSlope &&
				fields->m_predSlopeSideways == player->m_isSideways &&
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
					fields->m_predSlopeFloorTop == predUpsideDown) {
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
			if (slidingDown && predDart(player) && predictedHoldingJump &&
				portableSlopeFloorTop(slope) == predUpsideDown) {
				outContact = false;
				outSlope = nullptr;
				return std::optional<float>(proposedPos.y);
			}
			bool platformerPushUp = outFlying && predictedHoldingJump &&
				(!slidingDown || player->m_isPlatformer);
			outPushUp = platformerPushUp;
			outDontHitGround = platformerPushUp && (!player->m_isPlatformer || !slopeIntersection);
			double magnitude = std::min(1.1, 0.8 / portableGetSlopeAngle(slope)) * newSlopeYVelocity * 1.4;
			if (slidingDown && !backwardsRamp) magnitude *= -1.0;
			outSlopeVelocity = magnitude * player->flipMod() * ((outFlying || predBall(player)) ? 0.75 : 1.0);
			outHasSlopeVelocity = true;
			outHasRotation = true;
			outRotationTarget = predictSlopeRotationTarget(player, slidingDown, backwardsRamp,
			isMovingLeftForSlope(player), portableGetSlopeAngle(slope));
			// m_groundYVelocity is the slope's predicted positive Y motion per physics second.
			float dt = physicsDt / 60.0f;
			if (dt > 0.0f && !predUpsideDown && delta->y > 0.0f) {
				outGroundYVelocity = delta->y / dt;
			} else if (dt > 0.0f && predUpsideDown && delta->x > 0.0f) {
				outGroundYVelocity = delta->x / dt;
			}
			fields->m_predLastSlopeYPos = *surfaceY;
			fields->m_predLastSlopeYPosRotated = *surfaceY - sidewaysRotationDeltaY;
			fields->m_predSlopeSideways = player->m_isSideways;
			fields->m_predSlopeWasMax = slopeWasMax;
			fields->m_predSlopeWasMin = slopeWasMin;
			return surfaceY;
		}

		bool foundContact = false;
		float contactedY = proposedPos.y;
		// [multi-slope ordering] Ghidra checkCollisions calls the section-vector sorter
		// (RVA 0x355b30) with comparator RVA 0x30b120: ascending GameObject::m_uniqueID
		// (offset 0x39c). It then visits section rows bottom-to-top, columns left-to-right
		// (outer m_sections index is the row). Recover that traversal rank for every
		// candidate instead of sorting all candidates by unique ID globally.
		std::unordered_map<GameObject*, size_t> sectionRank;
		if (auto* layer = player->m_gameLayer) {
			size_t cellOrder = 0;
			int lastRow = static_cast<int>(layer->m_sections.size()) - 1;
			int bottomRow = std::clamp(layer->m_bottomSectionIndex, 0, std::max(lastRow, 0));
			int topRow = std::clamp(layer->m_topSectionIndex, 0, std::max(lastRow, 0));
			for (int row = bottomRow; row <= topRow; ++row) {
				auto* rowSections = layer->m_sections[row];
				if (!rowSections) continue;
				int lastCol = static_cast<int>(rowSections->size()) - 1;
				int leftCol = std::clamp(layer->m_leftSectionIndex, 0, std::max(lastCol, 0));
				int rightCol = std::clamp(layer->m_rightSectionIndex, 0, std::max(lastCol, 0));
				for (int col = leftCol; col <= rightCol; ++col, ++cellOrder) {
					auto* cell = (*rowSections)[col];
					if (!cell) continue;
					for (auto* object : *cell) {
						if (object) sectionRank.emplace(object, cellOrder);
					}
				}
			}
		}
		std::vector<GameObject*> orderedSlopes;
		orderedSlopes.reserve(player->m_potentialSlopeMap.size());
		for (const auto& [id, candidate] : player->m_potentialSlopeMap) {
			(void) id;
			if (candidate) orderedSlopes.push_back(candidate);
		}
		std::sort(orderedSlopes.begin(), orderedSlopes.end(), [&](GameObject* a, GameObject* b) {
			auto ia = sectionRank.find(a);
			auto ib = sectionRank.find(b);
			if (ia != sectionRank.end() && ib != sectionRank.end() && ia->second != ib->second) {
				return ia->second < ib->second;
			}
			return a->m_uniqueID < b->m_uniqueID;
		});

		for (GameObject* slope : orderedSlopes) {
			if (!slope || slope->getGroupDisabled()) continue;

			if (!isPredictableSurfaceSlope(player, slope, predUpsideDown)) {
				// [case2 wrong-side] port the non-damaging flying/Ball/Spider path. Dart has
				// extra allowDartSlideTimer/damage rules and stays on fallback.
				bool flying = predFlying(player);
				bool ball = predBall(player);
				bool basicLike = predBasic(player) || predSpider(player);
				if (!flying && !ball && !basicLike) {
					logSlopeFallback(player, "wrong-side-unsupported-mode", slope);
					return std::nullopt;
				}
				if (slope->getType() != GameObjectType::Slope) {
					logSlopeFallback(player, "wrong-side-not-slope", slope);
					return std::nullopt;
				}
				bool hazard = slope->m_slopeIsHazard;
				// RENAMED_BINDINGS maps m_allowDartSlideTimer to binding m_stateDartSlide.
				bool dartLethal = predDart(player) && player->m_stateDartSlide <= 0;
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
				if (isMovingLeftForSlope(player)) slidingDown = !slidingDown;
				if (predUpsideDown) slidingDown = !slidingDown;
				bool backwardsRamp = false;
				float tickDt = physicsDt / 60.0f;
				double playerDeltaX = player->m_playerSpeed * player->m_speedMultiplier * tickDt;
				if (delta->x > playerDeltaX) {
					backwardsRamp = (!predUpsideDown && slidingDown) ||
						(predUpsideDown && !slidingDown);
					slidingDown = !slidingDown;
				}
				bool touching = predUpsideDown ? proposedPos.y < *surfaceY :
					proposedPos.y > *surfaceY;
				float slideStickiness = slidingDown ? 1.0f : 0.0f;
				if (player->m_wasOnSlope) slideStickiness *= 4.0f;
				// source: forced || isMovingDown extends stickiness by the moving slope distance.
				bool isMovingDown = (!predUpsideDown && delta->y > 0.0f) ||
					(predUpsideDown && delta->y < 0.0f);
				if (isMovingDown) {
					float slopeYDiff = std::min(std::abs(delta->y), 5.0f * tickDt);
					slideStickiness += slopeYDiff;
				}
				// case2 overrides stickiness after the moving-slope extension.
				if (slidingDown) slideStickiness = 0.0f;
				else if (flying && predictedHoldingJump) slideStickiness = player->m_wasOnSlope ? 2.0f : 1.0f;
				bool slopeIntersection = player->m_wasOnSlope &&
					player->m_collidingWithSlopeId != slope->m_uniqueID &&
					player->m_isCurrentSlopeTop != portableSlopeFloorTop(slope);
				bool special = !slopeIntersection && (!flying || !slidingDown) && !player->m_isOnSlope;
				bool stickyTouch = predUpsideDown ?
					(proposedPos.y < *surfaceY + slideStickiness) :
					(proposedPos.y > *surfaceY - slideStickiness);
				bool collide = touching || (special && stickyTouch);
				if (!collide) continue;
				if (player->m_isPlatformer) {
					CCRect playerRect = getPlayerRect(player, proposedPos);
					CCRect extended = CCRectMake(playerRect.origin.x - 2.0f, playerRect.origin.y - 10.0f,
						playerRect.size.width + 4.0f, playerRect.size.height + 20.0f);
					if (!slopeRect.intersectsRect(extended)) continue;
				}
				bool forcedSafeHead = false;
				if (!flying && !ball) {
					// Cube/Robot/Spider wrong-side head hit: only the harmless graze is predicted.
					if (hazard) {
						// Hazard wrong-side contact reaches the common dontCrash check below.
						if (!player->m_ignoreDamage) {
							if (player->m_maybeCanRunIntoBlocks) outWouldDamage = true;
							else outWouldDestroy = true;
							return std::optional<float>(proposedPos.y);
						}
						outDamageIgnored = true;
					} else {
						// isSafeMode/isSafeFlip bypass both the 2-unit tolerance and damage.
						// The early non-lethal manipulation snaps to slopeY and clamps velocity
						// toward -2 (upright) / +2 (upside-down), then returns before slope state.
						forcedSafeHead = player->isSafeMode(0.1f) || player->isSafeFlip(0.1f);
						// Once m_stateHitHead is already >= 1, the special head-hit branch is
						// skipped entirely. Non-hazard contacts continue through dontCrash and
						// the case2 non-landing path (velocity clamped toward the slope), which
						// the common wrong-side state below models.
						if (!forcedSafeHead && player->m_stateHitHead < 1) {
							bool stillHitting = predUpsideDown ? proposedPos.y + 2.0f < *surfaceY :
								proposedPos.y - 2.0f > *surfaceY;
							if (stillHitting) {
								if (!player->m_ignoreDamage) {
									if (player->m_maybeCanRunIntoBlocks) outWouldDamage = true;
									else outWouldDestroy = true;
									return std::optional<float>(proposedPos.y);
								}
								outDamageIgnored = true;
							} else {
								// A non-contacting harmless graze does not override a real contact.
								if (!foundContact) outSafeGraze = true;
								continue;
							}
						}
					}
					// m_ignoreDamageEditor skips the destroy return after setting
					// canJump/onGround false, then proceeds to the common contact state below.
				}

				// The common dontCrash check: hazard or a Dart without slide timer is lethal
				// unless the editor bypass is set. PlayLayer's ignore-damage path records
				// damage and returns without applying slope contact.
				bool unsafe = hazard || (dartLethal && player->m_stateHitHead <= 0);
				if (unsafe) {
					if (player->m_ignoreDamage) {
						outDamageIgnored = true;
					} else if (player->m_maybeCanRunIntoBlocks) {
						outWouldDamage = true;
						return std::optional<float>(proposedPos.y);
					} else {
						outWouldDestroy = true;
						return std::optional<float>(proposedPos.y);
					}
				}

				// Flying modes (except Dart) and Ball slide along a wrong-side slope without
				// destroying the player. This branch replaces hitGround with the case2 clamps.
				// Objects are processed in engine order. A later slope contact overwrites
				// the current predicted contact and its derived velocity/rotation outputs.
				foundContact = true;
				contactedY = *surfaceY;
				outWrongSide = true;
				outKnockDown = forcedSafeHead || (flying && !predictedHoldingJump && slidingDown);
				outDontHitGround = !predictedHoldingJump && (flying || ball) && slidingDown &&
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
					((flying || predBall(player)) ? 0.75 : 1.0);
				outHasSlopeVelocity = true;
				outHasRotation = true;
				outRotationTarget = predictSlopeRotationTarget(player, slidingDown, backwardsRamp,
			isMovingLeftForSlope(player), portableGetSlopeAngle(slope));
				if (forcedSafeHead) {
					// safe-mode basic head hit returns after position/velocity manipulation;
					// it does not set slope velocity/rotation or hitGround state.
					outHasSlopeVelocity = false;
					outHasRotation = false;
					outSlope = nullptr;
					outSlopeVelocity = 0.0;
					outLastSlopeYVelocity = 0.0;
					outGroundYVelocity = 0.0;
				}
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
			float slopeTolerance = slopeIntersection && !player->m_isPlatformer ? 20.0f * player->getScale() : 0.0f;
			auto surfaceY = getStaticSlopeY(player, slope, proposedPos, *delta, nullptr, nullptr, slopeTolerance);
			if (!surfaceY) return std::nullopt;

			// slidingDown is set from the slope's uphill direction and inverted when moving left.
			bool slidingDown = !slope->m_slopeUphill;
			if (isMovingLeftForSlope(player)) slidingDown = !slidingDown;
			if (predUpsideDown) slidingDown = !slidingDown;
			bool backwardsRamp = false;
			float tickDt = physicsDt / 60.0f;
			double playerDeltaX = player->m_playerSpeed * player->m_speedMultiplier * tickDt;
			if (delta->x > playerDeltaX) {
				backwardsRamp = (!predUpsideDown && slidingDown) ||
					(predUpsideDown && !slidingDown);
				slidingDown = !slidingDown;
			}
			float slideStickiness = slidingDown;
			// m_isJumping is not in the 2.2091 binding; ground contact is equivalent for the
			// non-flying Cube/Robot path (an airborne jump relies on touchingNormally instead).
			// For flying modes the `(!m_isJumping || isFlying())` term is true, but ship
			// holding jump suppresses the sticky-landing special case.
			bool notJumping = predictedFlags ? !predictedFlags->isJumping :
				(player->m_isOnGround || player->m_touchingGround);
			bool special = outFlying ? (slidingDown && (!predShip(player) || !predictedHoldingJump)) :
				(slidingDown && notJumping);
			bool touchingNormally = predUpsideDown ? proposedPos.y > *surfaceY :
				proposedPos.y < *surfaceY;
			bool sticking = predUpsideDown ? proposedPos.y > *surfaceY - slideStickiness :
				proposedPos.y < *surfaceY + slideStickiness;
			bool collide = touchingNormally || (special && sticking);
			if (!collide) continue;
			if (player->m_isPlatformer) {
				CCRect playerRect = getPlayerRect(player, proposedPos);
				CCRect extended = CCRectMake(playerRect.origin.x - 2.0f, playerRect.origin.y - 10.0f,
					playerRect.size.width + 4.0f, playerRect.size.height + 20.0f);
				if (!slopeRect.intersectsRect(extended)) continue;
			}
			// same early return as the already-on-slope case for Dart holding jump downhill.
			if (slidingDown && predDart(player) && predictedHoldingJump &&
				portableSlopeFloorTop(slope) == predUpsideDown) {
				continue;
			}

			// Objects are processed in engine order. A later slope contact overwrites the
			// current predicted contact and its derived velocity/rotation outputs.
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
			bool pushUp = outFlying && predictedHoldingJump && (!slidingDown || player->m_isPlatformer);
			outPushUp = pushUp;
			outDontHitGround = pushUp && (!player->m_isPlatformer || !slopeIntersection);
			double magnitude = std::min(1.1, 0.8 / portableGetSlopeAngle(slope)) * newSlopeYVelocity * 1.4;
			if (slidingDown && !backwardsRamp) magnitude *= -1.0;
			outSlopeVelocity = magnitude * player->flipMod() * ((outFlying || predBall(player)) ? 0.75 : 1.0);
			outHasSlopeVelocity = true;
			outHasRotation = true;
			outRotationTarget = predictSlopeRotationTarget(player, slidingDown, backwardsRamp,
			isMovingLeftForSlope(player), portableGetSlopeAngle(slope));
			float dt = tickDt;
			if (dt > 0.0f && !predUpsideDown && delta->y > 0.0f) {
				outGroundYVelocity = delta->y / dt;
			} else if (dt > 0.0f && predUpsideDown && delta->x > 0.0f) {
				outGroundYVelocity = delta->x / dt;
			}
		}

		if (outSafeGraze) {
			// A harmless graze is an early return inside that one slope call and has no
			// side effect on the ordered collision loop. A different, later real slope
			// contact therefore remains the result instead of poisoning the tick.
			if (!foundContact) return std::optional<float>(proposedPos.y);
		}
		outContact = foundContact;
		return foundContact ? std::optional<float>(contactedY) : std::optional<float>(proposedPos.y);
	}

	// [F-block prediction] PlayerObject::didHitHead -> hardFlipGravity for an active
	// m_stateFlipGravity (source m_flipBlockTimer) timer. The later block candidates in this
	// same ordered collision pass observe the flipped gravity. This only updates predicted
	// state; the real engine performs the live flip during its own collision pass.
	static void predictHeadHitGravityFlip(
		PlayerObject* player, PlayerBlockCollisionState& playerState, bool isBlockOnHeadSide) {
		if (!isBlockOnHeadSide || player->m_stateFlipGravity <= 0) return;
		playerState.m_isUpsideDown = !playerState.m_isUpsideDown;
		// hardFlipGravity: flipGravity(!old, true); setYVelocity(-2 * flipMod(), 42)
		// after the flip, where flipMod is -1 when upside down and +1 otherwise.
		playerState.m_yVelocity = playerState.m_isUpsideDown ? 2.0 : -2.0;
		playerState.m_gravityFlipped = true;
		playerState.m_didHitHead = true;
		// didHitHead: m_isJumping = true; m_onGround = false.
		playerState.m_isJumping = true;
		playerState.m_onGround = false;
		// didHitHead checks m_noAutoJumpTimer (bound as m_stateNoAutoJump) and then
		// clears m_canJump, m_isJumpUnused, and m_holdingJump.
		if (player->m_stateNoAutoJump > 0) {
			playerState.m_canJumpCleared = true;
			playerState.m_jumpFlagsCleared = true;
		}
	}

	// PlayerObject::collidedWithObjectInternal
	// false for a block it can't predict yet
	static bool collideWithBlock(PlayerObject* player, GameObject* block, PlayerBlockCollisionState& playerState,
		bool predictsStaticSlope, float tickPhysicsDt) {
		if (!predictsStaticSlope && (player->m_isOnSlope || !player->m_potentialSlopeMap.empty())) return false;

		// moving blocks make the player snap from further inside them (by how fast they move) and change its velocity
		CCPoint blockPos = block->getRealPosition();
		CCPoint lastBlockPos = block->getLastPosition();
		bool blockIsMoving = blockPos.x != lastBlockPos.x || blockPos.y != lastBlockPos.y;
		CCPoint predictedBlockDelta(0.0f, 0.0f);
		// Query the upcoming command delta even when the block was stationary on the
		// previous tick. A block can start moving this tick, and that movement must be
		// included in both its collision geometry and the velocity it transfers.
		auto predictedDelta = getPredictedSlopeDelta(player, block, tickPhysicsDt);
		if (predictedDelta) {
			predictedBlockDelta = *predictedDelta;
		} else if (blockIsMoving) {
			return false;
		}
		CCPoint newBlockPos = blockPos + predictedBlockDelta;

		// how far into the block the player can be and still get snapped out instead of dying
		double margin = 10.0;
		if (player->m_stateScale > 0) margin = 15.0;
		if (predFlying(player)) margin = 6.0;

		// collidedWithObjectInternal's moving-object path. getScalePosDelta() shifts the
		// older edge position, so blockMovedY describes the edge facing the player.
		float blockGrewY = block->getScalePosDelta().y;
		bool blockIsAbovePlayer = newBlockPos.y > playerState.m_pos.y;
		float lastBlockY = lastBlockPos.y;
		lastBlockY += blockIsAbovePlayer ? blockGrewY : -blockGrewY;

		float blockMovedY = 0.0f;
		if (newBlockPos != lastBlockPos) blockMovedY = newBlockPos.y - lastBlockY;

		// Vanilla transfers a block's velocity only when it moves toward the player's feet.
		bool blockMovesTowardsFeet = blockMovedY * player->flipMod() > 0.0f;
		float blockYVelocity = 0.0f;
		if (blockMovesTowardsFeet) {
			blockYVelocity = tickPhysicsDt > 0.0f ? blockMovedY / tickPhysicsDt : 0.0f;
			margin += std::abs(blockYVelocity);
			playerState.m_groundYVelocity = blockYVelocity;
			playerState.m_hasBlockGroundYVelocity = true;
			playerState.m_blockGroundYVelocity = blockYVelocity;
		}

		float halfHitboxHeight = predictedPlayerSize(player).height * 0.5f;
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
		// Move actions run before PlayerObject::update/checkCollisions. Use the predicted
		// upcoming command delta so this is the block's new position for this tick.
		blockRect.origin.x += predictedBlockDelta.x;
		blockRect.origin.y += predictedBlockDelta.y;

		// [platformer block response] collidedWithObjectInternal's platformer-only branch:
		// a non-passable wall calls updateCollideLeft/Right and zeroes m_platformerXVelocity
		// when the player was moving into that side. The player is snapped to the wall face.
		// The raw 2.2091 evidence is m_platformerXVelocity at +0x160 and updateCollideRight/
		// Left at RVAs 0x4f24a0 / 0x4f2400.
		if (player->m_isPlatformer && !block->m_isPassable && playerState.m_platformerXVelocity != 0.0) {
			CCRect playerRect = getPlayerRect(player, playerState.m_pos);
			CCRect lastRect = getPlayerRect(player, playerState.m_lastPos);
			constexpr float sideEps = 0.001f;
			bool overlapsY = playerRect.getMaxY() > blockRect.getMinY() && playerRect.getMinY() < blockRect.getMaxY();
			double vx = playerState.m_platformerXVelocity;
			if (overlapsY && vx > 0.0 && lastRect.getMaxX() <= blockRect.getMinX() + sideEps &&
				playerRect.getMaxX() > blockRect.getMinX() && playerRect.getMinX() < blockRect.getMinX()) {
				playerState.m_pos.x = blockRect.getMinX() - playerRect.size.width * 0.5f;
				playerState.m_platformerXVelocity = 0.0;
				playerState.m_platformerXVelocityChanged = true;
				return true;
			}
			if (overlapsY && vx < 0.0 && lastRect.getMinX() >= blockRect.getMaxX() - sideEps &&
				playerRect.getMinX() < blockRect.getMaxX() && playerRect.getMaxX() > blockRect.getMaxX()) {
				playerState.m_pos.x = blockRect.getMaxX() + playerRect.size.width * 0.5f;
				playerState.m_platformerXVelocity = 0.0;
				playerState.m_platformerXVelocityChanged = true;
				return true;
			}
		}

		double blockTop = blockRect.getMaxY();
		double blockBottom = blockRect.getMinY();

		bool cameFromAbove = bottomEdge >= blockTop || lastBottomEdge >= blockTop;
		bool cameFromBelow = topEdge <= blockBottom || lastTopEdge <= blockBottom;

		bool isUpsideDown = playerState.m_isUpsideDown;

		int lastTouchedBlockID = isUpsideDown ? player->m_prevCollisionBottom : player->m_prevCollisionTop;
		bool wasTouchingBlock = block->m_uniqueID == lastTouchedBlockID;

		// flying modes and ball (or any mode with these states) snap to either side of a block,
		// everything else only to the side gravity pulls it into
		bool isEitherSideMode = predFlying(player) || predBall(player);
		bool hasEitherSideState = player->m_stateHitHead > 0 || player->m_stateFlipGravity > 0;
		bool snapsEitherSide = !block->m_isPassable && (isEitherSideMode || hasEitherSideState);

		// D block is m_stateDartSlide > 0
		bool canSnap = !predDart(player) || player->m_stateDartSlide > 0;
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

		bool isBlockOnHeadSide;
		if (!isUpsideDown) {
			isBlockOnHeadSide = blockBottom >= bottomEdge || blockBottom >= lastBottomEdge;
		} else {
			isBlockOnHeadSide = topEdge >= blockTop || lastTopEdge >= blockTop;
		}

		double snappedY = snapsOnTop ? blockTop + halfHitboxHeight : blockBottom - halfHitboxHeight;

		// which way the block pushes the player out, up or down
		int pushDirection = snapsOnTop ? 1 : -1;

		bool isMovingAwayFromBlock = playerState.m_yVelocity * pushDirection > 0.0;
		bool blockIsTooFast = std::abs(blockYVelocity) > 5.0f;

		if (isMovingAwayFromBlock && !blockIsTooFast) {
			// Moving away from a stationary block does nothing, unless the block is
			// moving the same way and catches up to the player.
			bool blockMovesSameWay = blockMovedY * pushDirection > 0.0f;
			if (!blockMovesSameWay) return true;

			int blockSide = isBlockOnHeadSide ? player->flipMod() : -player->flipMod();

			// A block must never push the player toward itself.
			if (pushDirection == blockSide) return true;

			// The block pushes the player with its own velocity, unless the player is
			// already moving away faster.
			double pushYVelocity = playerState.m_groundYVelocity;
			if (isBlockOnHeadSide) pushYVelocity += pushDirection;

			bool isFasterThanPush =
				playerState.m_yVelocity * pushDirection > pushYVelocity * pushDirection;
			double newYVelocity = isFasterThanPush ? playerState.m_yVelocity : pushYVelocity;

			playerState.m_pos.y = static_cast<float>(snappedY);
			playerState.m_yVelocity = physics::roundVelocity(newYVelocity);
		} else {
			playerState.m_pos.y = static_cast<float>(snappedY);
			if (predNormal(player)) nudgeXToBlock(player, block, playerState);

			// Flying modes inherit the velocity of a ceiling moving away from them for
			// one tick so they can keep up with it.
			bool matchesBlockVelocity = isBlockOnHeadSide && blockMovesTowardsFeet && predFlying(player);
			playerState.m_yVelocity =
				matchesBlockVelocity ? physics::roundVelocity(blockYVelocity) : 0.0;

			if (!isBlockOnHeadSide) playerState.m_groundYVelocity = blockYVelocity;
		}

		playerState.m_touchedBlock = block;

		// F block is m_stateFlipGravity > 0
		predictHeadHitGravityFlip(player, playerState, isBlockOnHeadSide);

		return true;
	}

	// [sideways prediction] PlayerObject::rotateGameplayObject rotates objects +90 degrees
	// around the player before colliding, then handleRotatedCollisionInternal turns the
	// numeric Y displacement back into world-X displacement. These helpers build the same
	// shadow geometry without mutating any live GameObject.
	static CCPoint rotateSidewaysPoint(const CCPoint& point, const CCPoint& pivot) {
		float dx = point.x - pivot.x;
		float dy = point.y - pivot.y;
		return CCPoint(pivot.x - dy, pivot.y + dx);
	}

	static CCRect rotateSidewaysRect(const CCRect& rect, const CCPoint& pivot) {
		CCPoint center(rect.getMidX(), rect.getMidY());
		CCPoint rotatedCenter = rotateSidewaysPoint(center, pivot);
		// A quarter turn swaps the bounding-box width and height.
		return CCRect(rotatedCenter.x - rect.size.height * 0.5f,
			rotatedCenter.y - rect.size.width * 0.5f, rect.size.height, rect.size.width);
	}


	// [sideways shadow geometry] Pure mathematical equivalent of rotating a slope with
	// PlayerObject::rotateGameplayObject. Nothing on the live GameObject is modified.
	struct SidewaysSlopeShadow {
		GameObject* object = nullptr;
		CCRect rect;
		CCPoint lineStart;
		CCPoint lineEnd;
		float angle = 0.0f;
		bool floorTop = false;
		bool uphill = false;

		float surfaceY(float x) const {
			float dx = lineEnd.x - lineStart.x;
			if (std::abs(dx) < 1e-6f) return lineStart.y;
			return lineStart.y + (x - lineStart.x) * (lineEnd.y - lineStart.y) / dx;
		}
	};

	static std::optional<SidewaysSlopeShadow> makeSidewaysSlopeShadow(
		GameObject* slope, const CCPoint& pivot) {
		if (!slope) return std::nullopt;
		CCRect originalRect = slope->getObjectRect();
		SidewaysSlopeShadow shadow;
		shadow.object = slope;
		shadow.rect = rotateSidewaysRect(originalRect, pivot);
		// The original surface runs from one diagonal corner of the slope rect to the
		// other. m_slopeUphill selects which corner starts the surface.
		CCPoint originalStart(originalRect.getMinX(),
			slope->m_slopeUphill ? originalRect.getMinY() : originalRect.getMaxY());
		CCPoint originalEnd(originalRect.getMaxX(),
			slope->m_slopeUphill ? originalRect.getMaxY() : originalRect.getMinY());
		shadow.lineStart = rotateSidewaysPoint(originalStart, pivot);
		shadow.lineEnd = rotateSidewaysPoint(originalEnd, pivot);
		float dx = shadow.lineEnd.x - shadow.lineStart.x;
		float dy = shadow.lineEnd.y - shadow.lineStart.y;
		shadow.angle = std::atan(std::abs(dy / dx));
		shadow.uphill = dy / dx > 0.0f;
		// determineSlopeDirection recomputes the surface side after the quarter turn.
		shadow.floorTop = !portableSlopeFloorTop(slope);
		return shadow;
	}

	// Read-only sideways slope contact. This currently handles the correct-gravity
	// (case1) surface for a player already riding the slope. Other sideways slope states
	// keep the uncollided movement-axis prediction instead of mutating live geometry.
	static std::optional<float> getSidewaysShadowSlopeY(PlayerObject* player,
		const CCPoint& pivot, const CCPoint& proposedPos, double axisVelocity, float tickPhysicsDt,
		CollisionPrediction& prediction) {
		if (!player->m_isOnSlope || !player->m_currentSlope) return std::nullopt;
		if (!predBasic(player) && !predFlying(player) && !predBall(player) && !predSpider(player))
			return std::nullopt;

		GameObject* slope = player->m_currentSlope;
		if (slope->getGroupDisabled()) return std::nullopt;
		auto delta = getPredictedSlopeDelta(player, slope, tickPhysicsDt);
		if (!delta) return std::nullopt;
		auto baseShadow = makeSidewaysSlopeShadow(slope, pivot);
		if (!baseShadow) return std::nullopt;
		SidewaysSlopeShadow shadow = *baseShadow;
		// Shift the shadow geometry by the predicted numeric-frame delta.
		shadow.rect.origin.x += delta->x;
		shadow.rect.origin.y += delta->y;
		shadow.lineStart.x += delta->x;
		shadow.lineStart.y += delta->y;
		shadow.lineEnd.x += delta->x;
		shadow.lineEnd.y += delta->y;

		// Wrong-side/underside contact is not re-derived in shadow geometry yet; keep the
		// uncollided prediction rather than feeding it into a Y-axis-only contact rule.
		if (player->m_isUpsideDown != shadow.floorTop) return std::nullopt;

		CCRect playerRect = getPlayerRect(player, proposedPos);
		float playerRadius = playerRect.size.height * 0.5f;
		float playerSlopeOffset = (playerRect.size.height / std::cos(shadow.angle)) * 0.5f;
		float slopeY = shadow.surfaceY(proposedPos.x);
		bool wasMax = false, wasMin = false;
		if (!shadow.floorTop) {
			float maxY = (playerRadius + shadow.rect.getMaxY());
			slopeY += playerSlopeOffset;
			if (slopeY >= maxY) { slopeY = maxY; wasMax = true; }
			if (slopeY <= shadow.rect.getMinY()) { slopeY = shadow.rect.getMinY(); wasMin = true; }
		} else {
			float minY = shadow.rect.getMinY() - playerRadius;
			slopeY -= playerSlopeOffset;
			if (slopeY <= minY) { slopeY = minY; wasMax = true; }
			if (slopeY >= shadow.rect.getMaxY()) { slopeY = shadow.rect.getMaxY(); wasMin = true; }
		}

		// Feet/stickiness early return from collidedWithSlopeInternal's on-slope path.
		bool slidingDown = !shadow.uphill;
		if (isMovingLeftForSlope(player)) slidingDown = !slidingDown;
		if (player->m_isUpsideDown != player->m_isSideways) slidingDown = !slidingDown;
		bool backwardsRamp = false;
		double playerDeltaX = player->m_playerSpeed * player->m_speedMultiplier * (tickPhysicsDt / 60.0);
		if (delta->x > playerDeltaX) {
			backwardsRamp = (!player->m_isUpsideDown && slidingDown) ||
				(player->m_isUpsideDown && !slidingDown);
			slidingDown = !slidingDown;
		}
		bool touchingNormally = player->m_isUpsideDown ? proposedPos.y > slopeY : proposedPos.y < slopeY;
		if (!touchingNormally) return std::nullopt;

		float newSlopeYVelocity = shadow.rect.size.height / shadow.rect.size.width /
			(player->m_playerSpeed * player->m_speedMultiplier);
		bool flying = predFlying(player);
		double magnitude = std::min(1.1f, 0.8f / shadow.angle) * newSlopeYVelocity * 1.4;
		if (slidingDown && !backwardsRamp) magnitude *= -1.0;
		double slopeVelocity = magnitude * player->flipMod() *
			((flying || predBall(player)) ? 0.75 : 1.0);

		prediction.slopeContact = true;
		prediction.slopeID = slope->m_uniqueID;
		prediction.slopeAngle = shadow.angle;
		prediction.slopeFloorTop = shadow.floorTop;
		prediction.slopeUphill = shadow.uphill;
		prediction.slopeWasOn = player->m_wasOnSlope;
		prediction.slopeOn = true;
		prediction.slopeLastYVelocity = newSlopeYVelocity;
		prediction.slopeTickDelta = *delta;
		prediction.slopeVelocity = slopeVelocity;
		prediction.hasSlopeRotation = true;
		prediction.slopeRotationTarget = predictSlopeRotationTarget(
			player, slidingDown, backwardsRamp, isMovingLeftForSlope(player), shadow.angle);
		prediction.slopeFlying = flying;
		prediction.slopeHitGround = true;
		prediction.slopeOnGround = true;
		prediction.slopeIsOnGround = true;
		prediction.slopeYVelocity = axisVelocity;
		auto* fields = static_cast<SIPlayerObject*>(player)->m_fields.operator->();
		CCPoint slopeWorld = slope->getRealPosition();
		float rotationDeltaY = (slopeWorld.x - pivot.x) - (slopeWorld.y - pivot.y);
		fields->m_predLastSlopeYPos = slopeY;
		fields->m_predLastSlopeYPosRotated = slopeY - rotationDeltaY;
		fields->m_predSlopeSideways = true;
		fields->m_predSlopeWasMax = wasMax;
		fields->m_predSlopeWasMin = wasMin;
		return slopeY;
	}

	// The ordinary collidedWithObjectInternal geometry, evaluated with a rotated block
	// rectangle while the player stays at its numeric cocos position (which is what GD
	// does inside handleRotatedCollisionInternal).
	static bool collideWithRotatedBlock(PlayerObject* player, GameObject* block, const CCRect& blockRect,
		PlayerBlockCollisionState& playerState, bool movingBlock) {
		// A moving object's real and last positions both get the same temporary rotation
		// offset. The caller translates the rect by its engine-predicted world delta first.
		CCPoint blockPos = block->getRealPosition();
		const CCPoint& lastBlockPos = block->getLastPosition();
		bool blockIsMoving = blockPos.x != lastBlockPos.x || blockPos.y != lastBlockPos.y;
		if (blockIsMoving && !movingBlock) return false;

		double margin = 10.0;
		if (player->m_stateScale > 0) margin = 15.0;
		if (predFlying(player)) margin = 6.0;

		CCSize playerSize = predictedPlayerSize(player);
		float halfHitboxHeight = playerSize.height * 0.5f;
		double movedY = playerState.m_pos.y - playerState.m_lastPos.y;
		double bottomEdge = static_cast<double>(playerState.m_pos.y - halfHitboxHeight) + margin;
		double lastBottomEdge = bottomEdge - movedY;
		double topEdge = static_cast<double>(playerState.m_pos.y + halfHitboxHeight) - margin;
		double lastTopEdge = topEdge - movedY;

		double blockTop = blockRect.getMaxY();
		double blockBottom = blockRect.getMinY();
		bool cameFromAbove = bottomEdge >= blockTop || lastBottomEdge >= blockTop;
		bool cameFromBelow = topEdge <= blockBottom || lastTopEdge <= blockBottom;
		bool isUpsideDown = playerState.m_isUpsideDown;

		int lastTouchedBlockID = isUpsideDown ? player->m_prevCollisionBottom : player->m_prevCollisionTop;
		bool wasTouchingBlock = block->m_uniqueID == lastTouchedBlockID;
		bool isEitherSideMode = predFlying(player) || predBall(player);
		bool hasEitherSideState = player->m_stateHitHead > 0 || player->m_stateFlipGravity > 0;
		bool snapsEitherSide = !block->m_isPassable && (isEitherSideMode || hasEitherSideState);
		bool canSnap = !predDart(player) || player->m_stateDartSlide > 0;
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

		bool isMovingAwayFromBlock = snapsOnTop ? playerState.m_yVelocity > 0.0 : playerState.m_yVelocity < 0.0;
		if (isMovingAwayFromBlock) return true;

		// The rotated vertical coordinate maps to the tracked sideways movement axis.
		double snappedY = snapsOnTop ? blockTop + halfHitboxHeight : blockBottom - halfHitboxHeight;
		playerState.m_pos.y = static_cast<float>(snappedY);
		playerState.m_yVelocity = 0.0;

		bool isBlockOnHeadSide;
		if (!isUpsideDown) {
			isBlockOnHeadSide = blockBottom >= bottomEdge || blockBottom >= lastBottomEdge;
		} else {
			isBlockOnHeadSide = topEdge >= blockTop || lastTopEdge >= blockTop;
		}
		predictHeadHitGravityFlip(player, playerState, isBlockOnHeadSide);
		return true;
	}

	// GJBaseGameLayer::checkCollisions' solid block loop
	// false when any block in it can't be predicted yet
	static bool collideWithBlocks(
		PlayerObject* player, PlayerBlockCollisionState& playerState, bool predictsStaticSlope,
		float tickPhysicsDt) {
		CCRect queryRect = getPlayerRect(player, playerState.m_pos);
		CCRect lastPlayerRect = getPlayerRect(player, playerState.m_lastPos);
		float minX = std::min(queryRect.getMinX(), lastPlayerRect.getMinX());
		float minY = std::min(queryRect.getMinY(), lastPlayerRect.getMinY());
		float maxX = std::max(queryRect.getMaxX(), lastPlayerRect.getMaxX());
		float maxY = std::max(queryRect.getMaxY(), lastPlayerRect.getMaxY());
		// collideWithBlock accepts contacts while the player is inside a mode-dependent
		// snap margin (6 for flying modes, 10 normally, 15 with m_stateScale). GD's
		// collision query must therefore return blocks slightly outside the exact
		// player rectangle as well; otherwise a block whose snap window the player
		// entered during this tick is never considered. Select the widest margin here
		// and let collideWithBlock's exact touched/snap checks reject the extras.
		constexpr float kBlockSnapQueryMargin = 15.0f;
		minX -= kBlockSnapQueryMargin;
		maxX += kBlockSnapQueryMargin;
		minY -= kBlockSnapQueryMargin;
		maxY += kBlockSnapQueryMargin;
		#ifdef GEODE_IS_WINDOWS
		CCPoint margin(0.0f, 0.0f);
		if (player->m_gameLayer && player->m_gameLayer->m_effectManager) {
			margin = getMoveQueryMargin(player->m_gameLayer->m_effectManager, tickPhysicsDt);
		}
		minX -= std::abs(margin.x);
		maxX += std::abs(margin.x);
		minY -= std::abs(margin.y);
		maxY += std::abs(margin.y);
		#endif
		queryRect = CCRectMake(minX, minY, maxX - minX, maxY - minY);
		CCArray* blocks = player->m_gameLayer->staticObjectsInRect(queryRect, true);
		std::unordered_set<int> visitedBlocks;

		// vanilla checks candidates in reverse, re-reading the player's hitbox after each one
		for (int i = static_cast<int>(blocks->count()) - 1; i >= 0; i--) {
			auto* block = static_cast<GameObject*>(blocks->objectAtIndex(i));
			if (block->getGroupDisabled()) continue;
			if (!visitedBlocks.insert(block->m_uniqueID).second) continue;

			CCRect testRect = block->getObjectRect();
			bool blockIsMoving = block->getRealPosition() != block->getLastPosition();
			auto predictedDelta = getPredictedSlopeDelta(player, block, tickPhysicsDt);
			if (predictedDelta) {
				testRect.origin.x += predictedDelta->x;
				testRect.origin.y += predictedDelta->y;
			} else if (blockIsMoving) {
				// Unsupported motion is only a blocker if its current/observed footprint
				// can actually reach the player. Far-away query candidates are harmless.
				CCRect observed = testRect;
				CCPoint seen = block->getRealPosition() - block->getLastPosition();
				observed.origin.x += seen.x;
				observed.origin.y += seen.y;
				CCRect playerRect = getPlayerRect(player, playerState.m_pos);
				if (!testRect.intersectsRect(playerRect) && !observed.intersectsRect(playerRect)) continue;
				return false;
			}
			bool isTouchingBlock = getPlayerRect(player, playerState.m_pos).intersectsRect(testRect);
			if (!isTouchingBlock) continue;

			// the current static slope is evaluated by getStaticCurrentSlopeY. a different
			// intersecting slope is still ambiguous and must stay on fallback.
			if (predictsStaticSlope &&
				isPredictableSurfaceSlope(player, block, playerState.m_isUpsideDown)) {
				continue;
			}

			// staticObjectsInRect can include non-physics pickups/decorations that the
			// engine's solid-block loop never treats as solids. They cannot change the
			// predicted trajectory, so they must not force fallback merely from intersecting.
			const GameObjectType type = block->getType();
			if (type == GameObjectType::Decoration ||
				type == GameObjectType::Collectible ||
				type == GameObjectType::SecretCoin ||
				type == GameObjectType::UserCoin) {
				continue;
			}

			// collisionCheckObjects ignores these during the physical pass.
			if (type == GameObjectType::CollisionObject) continue;

			// [hazard outcomes] Hazards are collected separately and judged after the solid/
			// slope traversal. Reproduce its circle + optional outer-OBB contact test and
			// record what the real engine would do without mutating live player state.
			if (type == GameObjectType::Hazard || type == GameObjectType::AnimatedHazard) {
				bool hazardColliding = isTouchingBlock;
				auto* layer = player->m_gameLayer;
				if (layer && block->m_objectRadius > 0.0f) {
					hazardColliding = layer->playerCircleCollision(player, block);
					if (hazardColliding && block->m_shouldUseOuterOb && layer->m_levelSettings &&
						!layer->m_levelSettings->m_fixRadiusCollision) {
						auto* objectOB = block->getOrientedBox();
						auto* playerOB = player->getOrientedBox();
						hazardColliding = objectOB->overlaps1Way(playerOB) &&
							playerOB->overlaps1Way(objectOB);
					}
				}
				if (!hazardColliding) continue;

				if (!playerState.m_touchedHazard) {
					playerState.m_touchedHazard = true;
					playerState.m_hazardID = block->m_uniqueID;
					// m_ignoreDamage is the editor-style immunity field in this build;
					// m_maybeCanRunIntoBlocks is play-layer immunity: it records damage but
					// does not destroy. Otherwise PlayLayer::destroyPlayer is called.
					bool damageIgnored = player->m_ignoreDamage || (layer && layer->m_ignoreDamage);
					bool wouldDamage = !damageIgnored && player->m_maybeCanRunIntoBlocks;
					playerState.m_hazardDamageIgnored = damageIgnored;
					playerState.m_hazardWouldDamage = wouldDamage;
					playerState.m_hazardWouldDestroy = !damageIgnored && !wouldDamage;
				}
				continue;
			}

			// collisionCheckObjects skips every already-activated effect object. This is safe
			// for rings, pads, portals and other non-solids whose activation can no longer fire.
			if (block->hasBeenActivatedByPlayer(player)) {
				playerState.m_activatedEffectIgnored = true;
				continue;
			}

			// Breakable objects share the solid collision response in GD's solid-object list.
			if (type == GameObjectType::Solid || type == GameObjectType::Breakable) {
				if (!collideWithBlock(player, block, playerState, predictsStaticSlope, tickPhysicsDt)) return false;
				continue;
			}

			// [jump-pad prediction] GJBaseGameLayer::bumpPlayer -> getBumpMod -> PlayerObject::propellPlayer.
			if (type == GameObjectType::YellowJumpPad || type == GameObjectType::PinkJumpPad ||
				type == GameObjectType::RedJumpPad) {
				if (!effectContactMatches(player, block)) continue;
				auto* effect = static_cast<EffectGameObject*>(block);
				if (!player->m_gameLayer ||
					!player->m_gameLayer->canBeActivatedByPlayer(player, effect)) {
					continue;
				}
				float bumpMod = 1.0f;
				if (type == GameObjectType::PinkJumpPad) {
					if (predShip(player)) bumpMod = 0.35f;
					else if (predBird(player)) bumpMod = 0.4f;
					else if (predBall(player)) bumpMod = 0.7f;
					else if (predSpider(player)) bumpMod = 0.7f;
					else bumpMod = 0.65f;
				} else if (type == GameObjectType::RedJumpPad) {
					float scale = player->getScale();
					if (predShip(player)) bumpMod = scale >= 1.0f ? 0.63f : 0.95f;
					else if (predBird(player)) bumpMod = scale >= 1.0f ? 0.6f : 0.98f;
					else bumpMod = 1.25f;
				}
				float scaleMod = player->getScale() == 1.0f ? 1.0f : 0.8f;
				// propellPlayer's setYVelocity argument is the bump modifier itself; the
				// standard jump start value is already represented by bumpMod's scale.
				double newVelocity = static_cast<double>(bumpMod) * 16.0 * player->flipMod() * scaleMod;
				if (predBall(player) || predSpider(player) || predSwing(player)) newVelocity *= 0.6;
				playerState.m_effectVelocitySet = true;
				playerState.m_effectYVelocity = newVelocity;
				playerState.m_effectJumpStarted = true;
				playerState.m_effectOnGround = false;
				playerState.m_effectCanJumpCleared = true;
				playerState.m_effectObjectID = block->m_uniqueID;
				playerState.m_yVelocity = newVelocity;
				playerState.m_onGround = false;
				playerState.m_isJumping = true;
				continue;
			}

			// [gravity-pad prediction] gravBumpPlayer: propellPlayer(0.8), then
			// flipGravity(!targetDirection, true), whose velocity multiplication is 0.5.
			if (type == GameObjectType::GravityPad) {
				if (!effectContactMatches(player, block)) continue;
				auto* effect = static_cast<EffectGameObject*>(block);
				bool targetDirection = !player->m_isSideways ? block->isFacingDown() : block->isFacingLeft();
				if (player->m_isUpsideDown != targetDirection || !player->m_gameLayer ||
					!player->m_gameLayer->canBeActivatedByPlayer(player, effect)) {
					continue;
				}
				float scaleMod = player->getScale() == 1.0f ? 1.0f : 0.8f;
				double newVelocity = 0.8 * 16.0 * player->flipMod() * scaleMod;
				if (predBall(player) || predSpider(player) || predSwing(player)) newVelocity *= 0.6;
				newVelocity *= 0.5;
				playerState.m_effectVelocitySet = true;
				playerState.m_effectYVelocity = newVelocity;
				playerState.m_effectGravityFlip = true;
				playerState.m_effectUpsideDown = !targetDirection;
				playerState.m_effectJumpStarted = true;
				playerState.m_effectOnGround = false;
				playerState.m_effectCanJumpCleared = true;
				playerState.m_effectObjectID = block->m_uniqueID;
				playerState.m_yVelocity = newVelocity;
				playerState.m_onGround = false;
				playerState.m_isJumping = true;
				playerState.m_isUpsideDown = !targetDirection;
				continue;
			}

			// [gravity-portal prediction] collisionCheckObjects calls flipGravity for these
			// three portal types. flipGravity only changes state when the target orientation
			// differs from the predicted current orientation.
			if (type == GameObjectType::InverseGravityPortal ||
				type == GameObjectType::NormalGravityPortal ||
				type == GameObjectType::GravityTogglePortal) {
				if (!effectContactMatches(player, block)) continue;
				auto* portal = static_cast<EffectGameObject*>(block);
				if (!player->m_gameLayer ||
					!player->m_gameLayer->canBeActivatedByPlayer(player, portal)) {
					continue;
				}
				bool targetUpsideDown = type == GameObjectType::GravityTogglePortal
					? !playerState.m_isUpsideDown
					: type == GameObjectType::InverseGravityPortal;
				if (playerState.m_isUpsideDown == targetUpsideDown) continue;

				// flipGravity: m_isUpsideDown = target; m_yVelocity *= 0.5 unless respawning;
				// m_canJump = false. It does not mark the player as jumping or change onGround.
				// (Respawn-time exception is not exposed in this binding; normal-play path halves.)
				double newVelocity = playerState.m_yVelocity * 0.5;
				playerState.m_effectVelocitySet = true;
				playerState.m_effectYVelocity = newVelocity;
				playerState.m_effectGravityFlip = true;
				playerState.m_effectUpsideDown = targetUpsideDown;
				playerState.m_effectJumpStarted = playerState.m_isJumping;
				playerState.m_effectOnGround = playerState.m_onGround;
				playerState.m_effectCanJumpCleared = true;
				playerState.m_effectObjectID = block->m_uniqueID;
				playerState.m_yVelocity = newVelocity;
				playerState.m_isUpsideDown = targetUpsideDown;
				playerState.m_gravityFlipped = true;
				playerState.m_canJumpCleared = true;
				continue;
			}

			// [size-portal prediction] PlayerObject::togglePlayerScale at RVA 0x4fecb0
			// writes m_vehicleSize at +0x9f8 to 1.0 (regular) or 0.6 (mini). It does not
			// directly multiply velocity; remaining particles/scale writes are visual.
			if (type == GameObjectType::RegularSizePortal || type == GameObjectType::MiniSizePortal) {
				if (!effectContactMatches(player, block)) continue;
				auto* portal = static_cast<EffectGameObject*>(block);
				if (!player->m_gameLayer || !player->m_gameLayer->canBeActivatedByPlayer(player, portal)) continue;
				auto target = playerState.m_effectMode;
				float targetSize = type == GameObjectType::MiniSizePortal ? 0.6f : 1.0f;
				if (target.vehicleSize == targetSize) continue;
				target.vehicleSize = targetSize;
				playerState.m_effectMode = target;
				g_predictedMode = &playerState.m_effectMode;
				playerState.m_effectModeChanged = true;
				playerState.m_effectVelocitySet = true;
				playerState.m_effectYVelocity = playerState.m_yVelocity;
				playerState.m_effectObjectID = block->m_uniqueID;
				continue;
			}

			// [mode-portal prediction] common gamemode toggles. The predicted mode is an
			// overlay for the remainder of this tick; the live PlayerObject is not changed.
			if (type == GameObjectType::ShipPortal || type == GameObjectType::CubePortal ||
				type == GameObjectType::BallPortal || type == GameObjectType::UfoPortal ||
				type == GameObjectType::RobotPortal || type == GameObjectType::WavePortal ||
				type == GameObjectType::SpiderPortal || type == GameObjectType::SwingPortal) {
				if (!effectContactMatches(player, block)) continue;
				auto* portal = static_cast<EffectGameObject*>(block);
				if (!player->m_gameLayer || !player->m_gameLayer->canBeActivatedByPlayer(player, portal)) continue;
				auto target = playerState.m_effectMode;
				target.ship = target.bird = target.ball = target.robot = target.spider = target.dart = target.swing = false;
				if (type == GameObjectType::ShipPortal) target.ship = true;
				else if (type == GameObjectType::BallPortal) target.ball = true;
				else if (type == GameObjectType::UfoPortal) target.bird = true;
				else if (type == GameObjectType::RobotPortal) target.robot = true;
				else if (type == GameObjectType::WavePortal) target.dart = true;
				else if (type == GameObjectType::SpiderPortal) target.spider = true;
				else if (type == GameObjectType::SwingPortal) target.swing = true;
				if (target.ship == playerState.m_effectMode.ship && target.bird == playerState.m_effectMode.bird &&
					target.ball == playerState.m_effectMode.ball && target.robot == playerState.m_effectMode.robot &&
					target.spider == playerState.m_effectMode.spider && target.dart == playerState.m_effectMode.dart &&
					target.swing == playerState.m_effectMode.swing) continue;

				// toggleFlyMode/toggleBirdMode/toggleDartMode/toggleSwingMode halve Y and
				// clear ground/canJump. Robot/Spider/Ball enabling do not; however their
				// switchedToMode(RobotPortal/BallPortal/SpiderPortal) disables an active
				// fly/dart/swing mode, whose disable path performs the same halving.
				auto const oldMode = playerState.m_effectMode;
				bool oldHalvesOnDisable = oldMode.ship || oldMode.bird || oldMode.dart || oldMode.swing;
				bool targetHalvesOnEnable = target.ship || target.bird || target.dart || target.swing;
				bool halvesVelocity = oldHalvesOnDisable || targetHalvesOnEnable;
				double newVelocity = halvesVelocity ? playerState.m_yVelocity * 0.5 : playerState.m_yVelocity;
				playerState.m_effectMode = target;
				g_predictedMode = &playerState.m_effectMode;
				playerState.m_effectModeChanged = true;
				playerState.m_effectVelocitySet = true;
				playerState.m_effectYVelocity = newVelocity;
				playerState.m_effectObjectID = block->m_uniqueID;
				playerState.m_effectJumpStarted = playerState.m_isJumping;
				playerState.m_effectOnGround = halvesVelocity ? false : playerState.m_onGround;
				playerState.m_effectCanJumpCleared = halvesVelocity;
				playerState.m_yVelocity = newVelocity;
				if (halvesVelocity) {
					playerState.m_onGround = false;
					playerState.m_canJumpCleared = true;
				}
				continue;
			}

			// [jump-ring prediction] common ringJump branches for ordinary and gravity rings.
			if (type == GameObjectType::YellowJumpRing || type == GameObjectType::PinkJumpRing ||
				type == GameObjectType::RedJumpRing || type == GameObjectType::GravityRing ||
				type == GameObjectType::GreenRing || type == GameObjectType::DropRing) {
				if (!effectContactMatches(player, block)) continue;
				if (!canPredictRingActivation(player, block) || playerState.m_touchedRing) continue;
				float scaleMod = player->getScale() == 1.0f ? 1.0f : 0.8f;
				double newVelocity = 0.0;
				bool flipsGravity = false;
				bool newUpsideDown = player->m_isUpsideDown;
				if (type == GameObjectType::DropRing) {
					double yVel = player->flipMod() * -15.0;
					if (!predFlying(player)) {
						if (!predRobot(player) && predSpider(player)) yVel *= 1.1;
					} else {
						yVel = player->flipMod() * -14.0;
						if (predBird(player)) yVel *= 0.8;
					}
					newVelocity = yVel; // setYVelocity rounds on the real call; predicted velocity stays unrounded
				} else {
					double finalYVelocity = player->m_yStart;
					if (type == GameObjectType::GravityRing) {
						finalYVelocity *= 0.8;
					} else if (type == GameObjectType::GreenRing) {
						if (predShip(player)) finalYVelocity *= 0.7;
						flipsGravity = true;
					} else if (type == GameObjectType::PinkJumpRing) {
						if (predShip(player)) finalYVelocity *= 0.37;
						else if (predBird(player)) finalYVelocity *= 0.42;
						else if (predBall(player)) finalYVelocity *= 0.77;
						else finalYVelocity *= 0.72;
					} else if (type == GameObjectType::RedJumpRing) {
						double scale = player->getScale();
						if (predShip(player)) finalYVelocity *= (scale == 1.0 ? 1.0 : 1.4);
						else if (predBird(player)) finalYVelocity *= (scale == 1.0 ? 1.02 : 1.36);
						else if (predBall(player)) finalYVelocity *= 1.34;
						else if (predRobot(player)) finalYVelocity *= 1.28;
						else if (predSpider(player)) finalYVelocity *= 1.34;
						else finalYVelocity *= 1.38;
					} else if (predRobot(player)) {
						finalYVelocity *= 0.9;
					}
					int velocityFlip = player->flipMod();
					if (type == GameObjectType::GreenRing) {
						// GreenRing calls flipGravity before setYVelocity; the new flipMod is used.
						newUpsideDown = !player->m_isUpsideDown;
						velocityFlip = -velocityFlip;
					}
					newVelocity = finalYVelocity * velocityFlip * scaleMod;
					if (predBall(player) || predSpider(player)) newVelocity *= 0.7;
					else if (predSwing(player)) newVelocity *= 0.6;
					if (type == GameObjectType::GravityRing) {
						// GravityRing flips after setYVelocity; flipGravity halves m_yVelocity.
						flipsGravity = true;
						newUpsideDown = !player->m_isUpsideDown;
						newVelocity *= 0.5;
					}
				}
				playerState.m_effectVelocitySet = true;
				playerState.m_effectYVelocity = newVelocity;
				playerState.m_effectGravityFlip = flipsGravity;
				playerState.m_effectUpsideDown = newUpsideDown;
				playerState.m_effectJumpStarted = type != GameObjectType::DropRing;
				playerState.m_effectOnGround = type == GameObjectType::DropRing ? playerState.m_onGround : false;
				playerState.m_effectCanJumpCleared = type != GameObjectType::DropRing;
				playerState.m_effectObjectID = block->m_uniqueID;
				playerState.m_yVelocity = newVelocity;
				if (flipsGravity) {
					playerState.m_effectUpsideDown = newUpsideDown;
					playerState.m_isUpsideDown = newUpsideDown;
				}
				playerState.m_onGround = playerState.m_effectOnGround;
				playerState.m_isJumping = playerState.m_effectJumpStarted;
				playerState.m_touchedRing = true;
				continue;
			}

			// [dash-ring prediction] startDashing returns immediately when the player is
			// already dashing. In that state touching a Dash/GravityDash ring does not
			// change the predicted trajectory, so it must not force degraded prediction.
			if ((type == GameObjectType::DashRing || type == GameObjectType::GravityDashRing) &&
				player->m_isDashing) {
				continue;
			}
			if ((type == GameObjectType::DashRing || type == GameObjectType::GravityDashRing) &&
				effectContactMatches(player, block) && canPredictRingActivation(player, block)) {
				auto* ring = static_cast<DashRingObject*>(block);
				float angle = ring->getObjectRotation();
				if (ring->isFlipX()) angle += 180.0f;
				auto normalize = [](float value) {
					value = std::fmod(value, 360.0f);
					if (value > 180.0f) value -= 360.0f;
					if (value < -180.0f) value += 360.0f;
					return value;
				};
				angle = normalize(angle);
				float directionOffset = 0.0f;
				if (!player->m_isPlatformer) {
					if (player->m_isSideways) directionOffset = -90.0f;
					if (player->m_isGoingLeft) directionOffset += 180.0f;
					if (directionOffset != 0.0f) angle = normalize(angle + directionOffset);
					if (angle > 90.0f || angle < -90.0f) angle = normalize(180.0f - angle);
					if (angle > 70.0f || angle < -70.0f) angle = angle < 0.0f ? -70.0f : 70.0f;
					if (directionOffset != 0.0f) angle = normalize(angle - directionOffset);
				}

				float radians = angle * 0.017453292f;
				double unitX = std::cos(radians);
				double unitY = std::sin(radians);
				double dashX;
				double dashY;
				if (player->m_isPlatformer) {
					// startDashing's platformer branch uses the stored dash speed
					// factor; after multiplying, the vector components become
					// velocity components consumed directly by update().
					float speed = ring->m_dashSpeed * 5.770002f;
					dashX = unitX * speed;
					dashY = unitY * speed;
				} else {
					if (std::abs(unitX) < 1e-6) {
						playerState.m_unsupportedEffect = true;
						playerState.m_unsupportedEffectID = block->m_uniqueID;
						playerState.m_unsupportedEffectType = static_cast<int>(type);
						return false;
					}
					// update() uses m_dashY as a slope multiplier times the normal
					// horizontal travel, and stores abs(m_dashY) in m_dashX.
					dashY = unitY / std::abs(unitX);
					dashX = std::abs(dashY);
				}

				playerState.m_effectVelocitySet = true;
				playerState.m_effectYVelocity = 0.0;
				playerState.m_effectJumpStarted = true;
				playerState.m_effectOnGround = false;
				playerState.m_effectCanJumpCleared = true;
				playerState.m_effectObjectID = block->m_uniqueID;
				playerState.m_effectDashActive = true;
				playerState.m_effectDashX = dashX;
				playerState.m_effectDashY = dashY;
				playerState.m_effectDashAngle = angle;
				playerState.m_effectDashStartTime = player->m_totalTime;
				playerState.m_effectDashRingID = block->m_uniqueID;
				if (type == GameObjectType::GravityDashRing) {
					playerState.m_effectGravityFlip = true;
					playerState.m_effectUpsideDown = !player->m_isUpsideDown;
					playerState.m_isUpsideDown = !player->m_isUpsideDown;
				}
				playerState.m_yVelocity = 0.0;
				playerState.m_onGround = false;
				playerState.m_isJumping = true;
				playerState.m_touchedRing = true;
				continue;
			}

			// [teleport prediction] TeleportPortal (28) is dispatched directly by
			// collisionCheckObjects; TeleportOrb (46) reaches teleportPlayer through
			// ringJump. Resolve the destination through the engine's read-only portal
			// target helpers and record it as an outcome. The live player is not moved.
			if (type == GameObjectType::TeleportPortal || type == GameObjectType::TeleportOrb) {
				if (!effectContactMatches(player, block)) continue;
				auto* layer = player->m_gameLayer;
				if (!layer) continue;
				auto* portal = static_cast<TeleportPortalObject*>(block);
				if (type == GameObjectType::TeleportOrb &&
					(!canPredictRingActivation(player, block) || playerState.m_touchedRing)) {
					continue;
				}
				if (!layer->canBeActivatedByPlayer(player, portal)) continue;
				auto* target = layer->getPortalTarget(portal);
				if (!target) {
					// No linked target: vanilla cannot teleport either, but retain the
					// unsupported classification rather than inventing a destination.
					playerState.m_unsupportedEffect = true;
					playerState.m_unsupportedEffectID = block->m_uniqueID;
					playerState.m_unsupportedEffectType = static_cast<int>(type);
					return false;
				}
				CCPoint destination = layer->getPortalTargetPos(portal, target, player);
				playerState.m_effectTeleport = true;
				playerState.m_effectTeleportX = destination.x;
				playerState.m_effectTeleportY = destination.y;
				playerState.m_effectTeleportObjectID = block->m_uniqueID;
				// teleportPlayer's m_gravityMode switch:
				// 1 => upright, 2 => upside-down, 3 => toggle current orientation.
				// Other values leave gravity untouched. A real flipGravity call halves Y velocity.
				if (portal->m_gravityMode >= 1 && portal->m_gravityMode <= 3) {
					bool targetUpsideDown = portal->m_gravityMode == 2 ? true :
						portal->m_gravityMode == 3 ? !playerState.m_isUpsideDown : false;
					if (targetUpsideDown != playerState.m_isUpsideDown) {
						double newVelocity = playerState.m_yVelocity * 0.5;
						playerState.m_effectVelocitySet = true;
						playerState.m_effectYVelocity = newVelocity;
						playerState.m_effectGravityFlip = true;
						playerState.m_effectUpsideDown = targetUpsideDown;
						playerState.m_effectJumpStarted = playerState.m_isJumping;
						playerState.m_effectOnGround = playerState.m_onGround;
						playerState.m_effectCanJumpCleared = true;
						playerState.m_effectObjectID = block->m_uniqueID;
						playerState.m_yVelocity = newVelocity;
						playerState.m_isUpsideDown = targetUpsideDown;
						playerState.m_gravityFlipped = true;
						playerState.m_canJumpCleared = true;
					}
				}
				if (portal->m_snapGround) {
					// teleportPlayer copies the player's current position into its grounded-position
					// reference only. It does not alter position or velocity in this collision.
					// Recorded as a source comment; no synthetic trajectory change is warranted.
				}
				// teleportPlayer: if redirectForceEnabled, redirectPlayerForce wins over the
				// static-force else-if. Disassembly passes XMM1 = (isFlipX ? 180 : 0) - getRotation()
				// with modifier/min/max at portal +0x764/+0x768/+0x76c.
				if (portal->m_redirectForceEnabled) {
					float rotation = (portal->isFlipX() ? 180.0f : 0.0f) - portal->getRotation();
					double newVelocity = physics::getRedirectedYVelocity(player, playerState.m_yVelocity, rotation,
						portal->m_redirectForceMod, portal->m_redirectForceMin, portal->m_redirectForceMax);
					playerState.m_effectVelocitySet = true;
					playerState.m_effectYVelocity = newVelocity;
					playerState.m_effectJumpStarted = playerState.m_isJumping;
					playerState.m_effectOnGround = playerState.m_onGround;
					playerState.m_effectCanJumpCleared = false;
					playerState.m_effectObjectID = block->m_uniqueID;
					playerState.m_yVelocity = newVelocity;
				} else if (portal->m_staticForceEnabled) {
					// teleportPlayer's static-force branch: ccpForAngle(rotation) is scaled by
					// m_staticForce, swapped in Sideways, then assigned or added to velocity.
					float rotation = (portal->isFlipX() ? 180.0f : 0.0f) - portal->getRotation();
					float radians = rotation * 0.017453292f;
					double forceX = static_cast<double>(std::cos(radians) * portal->m_staticForce);
					double forceY = static_cast<double>(std::sin(radians) * portal->m_staticForce);
					if (player->m_isSideways) std::swap(forceX, forceY);
					if (portal->m_staticForceAdditive) {
						playerState.m_yVelocity += forceY;
						if (player->m_isPlatformer) {
							playerState.m_platformerXVelocity += forceX;
							playerState.m_platformerXVelocityChanged = true;
						}
					} else {
						playerState.m_yVelocity = forceY;
						if (player->m_isPlatformer) {
							playerState.m_platformerXVelocity = forceX;
							playerState.m_platformerXVelocityChanged = true;
						}
					}
					playerState.m_effectVelocitySet = true;
					playerState.m_effectYVelocity = playerState.m_yVelocity;
					playerState.m_effectJumpStarted = playerState.m_isJumping;
					playerState.m_effectOnGround = playerState.m_onGround;
					playerState.m_effectCanJumpCleared = false;
					playerState.m_effectObjectID = block->m_uniqueID;
				}
				// redirectDash only runs when already dashing. The native branch converts
				// dashX/Y to floats, turns the vector toward the portal angle by the closest
				// direction delta, then stores the rotated dash vector and wrapped angle.
				// Non-platformer dashing does not run this branch.
				if (portal->m_redirectDash &&
					(player->m_isDashing || playerState.m_effectDashActive)) {
					bool hadPredictedDash = playerState.m_effectDashActive;
					double dashX = hadPredictedDash ? playerState.m_effectDashX : player->m_dashX;
					double dashY = hadPredictedDash ? playerState.m_effectDashY : player->m_dashY;
					double dashStartTime = hadPredictedDash ? playerState.m_effectDashStartTime : player->m_dashStartTime;
					int dashRingID = hadPredictedDash ? playerState.m_effectDashRingID : static_cast<int>(portal->m_uniqueID);
					float rotation = (portal->isFlipX() ? 180.0f : 0.0f) - portal->getRotation();
					float angleDifference = GJBaseGameLayer::convertToClosestDirection(
						rotation * 0.017453292f - static_cast<float>(std::atan2(dashY, dashX)), 3.1415927f);
					float rotatedX = static_cast<float>(dashX);
					float rotatedY = static_cast<float>(dashY);
					if (angleDifference != 0.0f) {
						float cosine = std::cos(angleDifference);
						float sine = std::sin(angleDifference);
						rotatedX = cosine * static_cast<float>(dashX) - sine * static_cast<float>(dashY);
						rotatedY = sine * static_cast<float>(dashX) + cosine * static_cast<float>(dashY);
					}
					int degrees = static_cast<int>(-std::atan2(rotatedY, rotatedX) * 57.29578f);
					if (player->m_isSideways) degrees -= 90;
					degrees %= 360;
					if (degrees < 0) degrees += 360;
					double storedAngle = -static_cast<double>(degrees);
					if (player->m_isSideways) std::swap(rotatedX, rotatedY);
					playerState.m_effectDashActive = true;
					playerState.m_effectDashX = rotatedX;
					playerState.m_effectDashY = rotatedY;
					playerState.m_effectDashAngle = storedAngle;
					playerState.m_effectDashStartTime = dashStartTime;
					playerState.m_effectDashRingID = dashRingID;
					playerState.m_yVelocity = 0.0;
					playerState.m_effectVelocitySet = true;
					playerState.m_effectYVelocity = 0.0;
					playerState.m_effectJumpStarted = playerState.m_isJumping;
					playerState.m_effectOnGround = playerState.m_onGround;
					playerState.m_effectCanJumpCleared = false;
					playerState.m_effectObjectID = block->m_uniqueID;
				}
				continue;
			}

			// [spider orb/pad] classic vertical landing solver. The resulting
			// destination is fed through the same predicted-teleport rebasing used by
			// teleport portals/orbs; gravity flips and the final velocity is +1/-1 from
			// setYVelocity(-flipMod(), 36) after the flip.
			if (type == GameObjectType::SpiderOrb || type == GameObjectType::SpiderPad) {
				if (!effectContactMatches(player, block)) continue;
				if (type == GameObjectType::SpiderOrb &&
					(!canPredictRingActivation(player, block) || playerState.m_touchedRing)) continue;
				auto* layer = player->m_gameLayer;
				if (!layer) continue;
				if (type == GameObjectType::SpiderPad &&
					!layer->canBeActivatedByPlayer(player, static_cast<EffectGameObject*>(block))) continue;
				bool newUpsideDown = !playerState.m_isUpsideDown;
				auto destination = predictClassicSpiderJump(player, playerState.m_isUpsideDown);
				if (!destination) {
					playerState.m_unsupportedEffect = true;
					playerState.m_unsupportedEffectID = block->m_uniqueID;
					playerState.m_unsupportedEffectType = static_cast<int>(type);
					return false;
				}
				playerState.m_effectTeleport = true;
				playerState.m_effectTeleportX = destination->x;
				playerState.m_effectTeleportY = destination->y;
				playerState.m_effectTeleportObjectID = block->m_uniqueID;

				// flipGravity(!m_isUpsideDown, true), then setYVelocity(-flipMod(), 36).
				// After the flip, flipMod is -1 for upside-down and +1 for upright.
				double newVelocity = newUpsideDown ? 1.0 : -1.0;
				playerState.m_effectGravityFlip = true;
				playerState.m_effectUpsideDown = newUpsideDown;
				playerState.m_isUpsideDown = newUpsideDown;
				playerState.m_gravityFlipped = true;
				playerState.m_effectVelocitySet = true;
				playerState.m_effectYVelocity = newVelocity;
				playerState.m_yVelocity = newVelocity;
				playerState.m_effectJumpStarted = playerState.m_isJumping;
				playerState.m_effectOnGround = false;
				playerState.m_onGround = false;
				playerState.m_effectCanJumpCleared = false;
				playerState.m_effectObjectID = block->m_uniqueID;
				if (type == GameObjectType::SpiderOrb) playerState.m_touchedRing = true;
				continue;
			}

			// Unactivated rings, pads, portals, triggers/force objects and other effect types
			// need their individual activation outcome modeled. Record which one blocked us.
			playerState.m_unsupportedEffect = true;
			playerState.m_unsupportedEffectID = block->m_uniqueID;
			playerState.m_unsupportedEffectType = static_cast<int>(type);
			return false;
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
		bool slopeWouldDestroy;
		bool slopeWouldDamage;
		bool slopeDamageIgnored;
		float x = 0.0f;
		double platformerXVelocity = 0.0;
		bool platformerXVelocityChanged = false;
		bool gravityFlipped = false;
		bool predictedUpsideDown = false;
		bool didHitHead = false;
		bool isJumping = false;
		bool onGround = true;
		bool canJumpCleared = false;
		bool jumpFlagsCleared = false;
		bool touchedHazard = false;
		int hazardID = 0;
		bool hazardWouldDestroy = false;
		bool hazardWouldDamage = false;
		bool hazardDamageIgnored = false;
		bool activatedEffectIgnored = false;
		bool unsupportedEffect = false;
		int unsupportedEffectID = 0;
		int unsupportedEffectType = 0;
		bool effectVelocitySet = false;
		double effectYVelocity = 0.0;
		bool effectGravityFlip = false;
		bool effectUpsideDown = false;
		bool effectJumpStarted = false;
		bool effectOnGround = true;
		bool effectCanJumpCleared = false;
		int effectObjectID = 0;
		bool effectDashActive = false;
		double effectDashX = 0.0;
		double effectDashY = 0.0;
		double effectDashAngle = 0.0;
		double effectDashStartTime = 0.0;
		int effectDashRingID = 0;
		bool outOfBoundsWouldDestroy = false;
		bool effectModeChanged = false;
		physics::PredictedMode effectMode;
		bool effectTeleport = false;
		double effectTeleportX = 0.0;
		double effectTeleportY = 0.0;
		int effectTeleportObjectID = 0;
		GameObject* touchedBlock = nullptr;
	};

	// [sideways prediction] dedicated world-X movement path. GD rotates each candidate
	// object around the player, calls the normal vertical collision code, then maps the
	// numeric displacement (dx,dy) back to world (dy,-dx). We do the same on copied
	// geometry, leaving live objects and their rects untouched.
	static std::optional<CollisionPrediction> getCollidedYSideways(PlayerObject* player,
		const CCPoint& lastPos, double axisDisp, double perpendicularDisp, double axisVelocity,
		float tickPhysicsDt, std::optional<bool> upsideDownOverride = std::nullopt,
		PredictedPlayerFlags const* predictedFlags = nullptr) {
#ifndef GEODE_IS_WINDOWS
		// Sideways slope geometry uses platform-specific slope helpers; stay on
		// the conservative uncollided path outside Windows.
		return std::nullopt;
#endif
		const bool predictedOrientation = predictedUpsideDown(player, upsideDownOverride);
		CollisionPrediction prediction;
		prediction.yDisplacement = axisDisp;
		if (player->m_isDead || player->m_wasTeleported) return std::nullopt;

		CCPoint worldPos = lastPos + CCPoint(static_cast<float>(axisDisp), static_cast<float>(perpendicularDisp));
		// Same boundary rule as the normal path: platformer clamps world X and
		// zeroes m_platformerXVelocity; otherwise a left-moving player is marked
		// out of bounds. Apply after collision processing, like GJBaseGameLayer::update.
		bool leftBoundPlatformerClamp = worldPos.x < -30.0f && player->m_isPlatformer;
		bool leftBoundOutOfBounds =
			worldPos.x < -30.0f && !player->m_isPlatformer && player->m_isGoingLeft &&
			player->m_isOutOfBounds;
		auto applyLeftBoundary = [&]() {
			if (leftBoundPlatformerClamp) {
				worldPos.x = -30.0f;
				prediction.platformerXVelocity = 0.0;
				prediction.platformerXVelocityChanged = true;
			}
			if (leftBoundOutOfBounds) prediction.outOfBoundsWouldDestroy = true;
		};

		double velocityAfter = axisVelocity;
		bool contacted = false;

		// Pure shadow geometry: no live slope is rotated or mutated during prediction.
		if (player->m_isOnSlope || !player->m_potentialSlopeMap.empty()) {
			CCPoint rotatedPlayer = rotateSidewaysPoint(worldPos, lastPos);
			auto shadowSlopeY = getSidewaysShadowSlopeY(
				player, lastPos, rotatedPlayer, velocityAfter, tickPhysicsDt, prediction);
			if (shadowSlopeY && prediction.slopeContact) {
				worldPos.x = lastPos.x + (*shadowSlopeY - lastPos.y);
				// case1 hitGround: zero weak/falling impact, restore only the >5 velocity case.
				double incoming = velocityAfter;
				bool preservesImpact = (!player->m_isUpsideDown && incoming > 5.0) ||
					(player->m_isUpsideDown && incoming < -5.0);
				if (!preservesImpact) velocityAfter = 0.0;
				prediction.slopeYVelocity = velocityAfter;
				prediction.slopeIsOnGround = !preservesImpact;
				prediction.slopeOnGround = true;
				prediction.slopeHitGround = true;
				// Predicted positive slope motion in the rotated numeric frame.
				double dt = tickPhysicsDt / 60.0;
				if (dt > 0.0 && prediction.slopeTickDelta.y > 0.0f) {
					prediction.slopeGroundYVelocity = prediction.slopeTickDelta.y / dt;
				}
				contacted = true;
			}
		}

		GJBaseGameLayer* layer = player->m_gameLayer;
		if (!layer) return std::nullopt;
		CCArray* blocks = layer->staticObjectsInRect(getPlayerRect(player, worldPos), true);
		if (!blocks || blocks->count() == 0) {
			applyLeftBoundary();
			prediction.yDisplacement = static_cast<double>(worldPos.x) - static_cast<double>(lastPos.x);
			return prediction;
		}

		for (int i = static_cast<int>(blocks->count()) - 1; i >= 0; --i) {
			auto* block = static_cast<GameObject*>(blocks->objectAtIndex(i));
			if (!block || block->getGroupDisabled()) continue;
			// Slopes were evaluated above in the real rotated geometry.
			if (block->getType() == GameObjectType::Slope) continue;
			if (block->getType() != GameObjectType::Solid) return std::nullopt;

			// Each collision call rotates the object around the player's current position.
			CCPoint framePos = worldPos;
			CCRect worldRect = block->getObjectRect();
			CCPoint real = block->getRealPosition();
			const CCPoint& previous = block->getLastPosition();
			bool movingBlock = real.x != previous.x || real.y != previous.y;
			CCPoint blockDelta;
			if (movingBlock) {
				auto predicted = getPredictedSlopeDelta(player, block, tickPhysicsDt);
				if (!predicted) return std::nullopt;
				blockDelta = *predicted;
				worldRect.origin.x += blockDelta.x;
				worldRect.origin.y += blockDelta.y;
			}
			CCRect rotatedRect = rotateSidewaysRect(worldRect, framePos);
			if (!getPlayerRect(player, framePos).intersectsRect(rotatedRect)) continue;

			CCPoint rotatedLast = rotateSidewaysPoint(lastPos, framePos);
			PlayerBlockCollisionState state = {
				.m_lastPos = rotatedLast,
				.m_pos = framePos,
				.m_yVelocity = velocityAfter,
				.m_lastSnappedBlock = player->m_objectSnappedTo,
				.m_lastSnappedOffsetX = player->m_snapDistance,
			};
			if (!collideWithRotatedBlock(player, block, rotatedRect, state, movingBlock)) return std::nullopt;

			// Inverse of GD's rotated displacement mapping:
			// world = oldWorld + (newNumeric.y - oldWorld.y, -(newNumeric.x - oldWorld.x))
			CCPoint oldWorld = worldPos;
			worldPos.x = oldWorld.x + (state.m_pos.y - oldWorld.y);
			worldPos.y = oldWorld.y - (state.m_pos.x - oldWorld.x);
			velocityAfter = state.m_yVelocity;
			contacted = true;
		}

		applyLeftBoundary();
		prediction.yDisplacement = static_cast<double>(worldPos.x) - static_cast<double>(lastPos.x);
		if (contacted) prediction.slopeYVelocity = velocityAfter;
		return prediction;
	}

	// GJBaseGameLayer::checkCollisions
	// the ypos it would leave the player at
	// given where PlayerObject::update moved it from and to, and the y velocity it left the player with
	// nullopt for a tick it can't predict yet
	static std::optional<CollidedYResult> getCollidedY(
		PlayerObject* player, const CCPoint& lastPos, const CCPoint& pos, double yVelocity,
		float tickPhysicsDt, std::optional<bool> upsideDownOverride = std::nullopt,
		PredictedPlayerFlags const* predictedFlags = nullptr) {
		const bool predictedUpsideDown = upsideDownOverride.value_or(player->m_isUpsideDown);
		const bool predictedOnGround = predictedFlags ? predictedFlags->onGround :
			(player->m_isOnGround || player->m_touchingGround);
		// [sideways] this solver is written in world-Y coordinates. Sideways movement
		// travels along world X, so its dedicated path must not feed this geometry.
		if (player->m_isSideways) return std::nullopt;
		// Sideways prediction uses the same movement-axis swap already performed by
		// physics::getMovementAxisPos and PlayerTickState's displacement swap. Slope
		// rotation also carries the sideways sign inversion.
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
		bool wouldDestroy = false;
		bool wouldDamage = false;
		bool damageIgnored = false;
		if (player->m_isOnSlope || !player->m_potentialSlopeMap.empty()) {
			predictedSlopeY = getPredictedSlopeY(player, pos, tickPhysicsDt, slopeContact, slopeSafeGraze,
				slopePushUp, slopeDontHitGround, slopeFlying, hasSlopeVelocity, slopeVelocity, slopeObject,
				slopeWasOn, slopeLastYVelocity, slopeGroundYVelocity, slopeTickDelta,
				hasSlopeRotation, slopeRotationTarget, slopeWrongSide, slopeKnockDown,
				wouldDestroy, wouldDamage, damageIgnored, 0.0f, upsideDownOverride, predictedFlags);
			if (!predictedSlopeY) return std::nullopt;
			if (slopeContact) {
				if (slopeWrongSide) {
					// case2: landedCorrectSide is false, so vanilla clamps into the slope-normal
					// direction instead of calling hitGround. knockDown then forces at least ±2.
					if (!predictedUpsideDown && yVelocity > 0.0) yVelocity = 0.0;
					if (predictedUpsideDown && yVelocity < 0.0) yVelocity = 0.0;
					if (slopeKnockDown) {
						if (!predictedUpsideDown && yVelocity > -2.0) yVelocity = -2.0;
						if (predictedUpsideDown && yVelocity < 2.0) yVelocity = 2.0;
					}
				} else
				// collidedWithSlopeInternal calls hitGround, which zeroes m_yVelocity. It then
				// restores a sufficiently strong incoming velocity after hitGround.
				// pushUp sets dontHitGround in collidedWithSlopeInternal, so this block is skipped.
				if (!slopeDontHitGround) {
					double incoming = yVelocity;
					bool preservesImpact = (!predictedUpsideDown && incoming > 5.0) ||
						(predictedUpsideDown && incoming < -5.0);
					if (!preservesImpact) yVelocity = 0.0;
					// hitGround sets m_isOnGround only when relative velocity is <= 5.
					slopeIsOnGround = !preservesImpact;
				}
				if (slopePushUp) {
					// later in collidedWithSlopeInternal, pushUp clamps velocity toward the sky
					if (!predictedUpsideDown && yVelocity < 2.0) yVelocity = 2.0;
					if (predictedUpsideDown && yVelocity > -2.0) yVelocity = -2.0;
				}
			}
		}
		bool predictsStaticSlope = predictedSlopeY.has_value();

		// Left of world x=-30. GJBaseGameLayer::update clamps platformer players to
		// x=-30 and zeroes their horizontal velocity. Otherwise a left-moving player
		// is marked out of bounds (the second consecutive tick destroys them).
		bool leftBoundOutOfBounds = false;
		bool leftBoundPlatformerClamp = pos.x < -30.0f && player->m_isPlatformer;
		if (pos.x < -30.0f && !leftBoundPlatformerClamp) {
			leftBoundOutOfBounds = player->m_isGoingLeft;
		}
		float currentY = pos.y;
		bool isOutOfBounds = leftBoundOutOfBounds;

		// m_unkAngle1 is the player's "height" (separate from hitbox height, but still matches for some gamemodes)
		float halfModeHeight = player->m_unkAngle1 * 0.5f;
		float miniOffset = 0.0f;
		if (predVehicleSize(player) != 1.0f) miniOffset = (1.0f - predVehicleSize(player)) * halfModeHeight;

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
		} else if (predictedUpsideDown) {
			// vanilla returns right after an upside down snap, skipping everything below
		if (player->isSafeFlip(0.1f)) {
			CollidedYResult result{};
			result.y = levelFloorSnapY;
			result.yVelocity = yVelocity;
			result.outOfBoundsWouldDestroy = leftBoundOutOfBounds && player->m_isOutOfBounds;
			return result;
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

			bool isShipHolding = predShip(player) && player->m_jumpBuffered;

			// while the portal floor/ceiling is moving (the gradual animation),
			// vanilla can put the velocity from before the snap back
			// m_maxPortalY is getMaxPortalY() from the end of the last tick
			float portalMovedY = gameLayer->getMaxPortalY() - gameState.m_maxPortalY;
			bool canRestoreVelocity = player->canStickToGround() && portalMovedY != 0.0f;

			float preSnapYVelocity = static_cast<float>(yVelocity);

			if (currentY > portalCeilingSnapY) {
				bool isFarPastCeiling = currentY > (portalCeilingSnapY + halfModeHeight);
				bool isBasicModeHeadHit = !predictedUpsideDown && player->destroyFromHitHead();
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
					if (!predictedUpsideDown) {
						restoresVelocity = isShipHolding && portalMovedY > 0.0f;
					} else {
						restoresVelocity = canRestoreVelocity && static_cast<double>(preSnapYVelocity) > yVelocity;
					}

					if (restoresVelocity) yVelocity = physics::roundVelocity(preSnapYVelocity);
				}
			} else if (currentY < portalFloorSnapY) {
				bool isFarPastFloor = currentY < (portalFloorSnapY - halfModeHeight);
				bool isBasicModeHeadHit = predictedUpsideDown && player->destroyFromHitHead();
				bool diesFromHeadHit = isBasicModeHeadHit && !player->isSafeHeadTest();

				if (diesFromHeadHit || (wasOnSlope && isFarPastFloor)) {
					isOutOfBounds = true;
				} else {
					bool isCameraZooming = gameState.m_cameraZoom != gameState.m_targetCameraZoom;
					bool snapsHigher = !player->canStickToGround() && isCameraZooming;
					currentY = portalFloorSnapY;
					if (snapsHigher) currentY += 1.0f;

					bool callsHitGround = (!predShip(player) && !predSwing(player)) || yVelocity < 0.0;
					if (isBasicModeHeadHit || callsHitGround) yVelocity = 0.0;

					bool restoresVelocity;
					if (!predictedUpsideDown) {
						restoresVelocity = canRestoreVelocity && yVelocity > static_cast<double>(preSnapYVelocity);
					} else {
						restoresVelocity = isShipHolding && portalMovedY < 0.0f;
					}

					if (restoresVelocity) yVelocity = physics::roundVelocity(preSnapYVelocity);
				}
			}
		}

		// Out of bounds for two consecutive ticks kills the player. Record that terminal
		// outcome instead of invalidating the prediction; the live engine still performs
		// the actual destruction.
		bool outOfBoundsWouldDestroy = isOutOfBounds && player->m_isOutOfBounds;

		if (predictsStaticSlope) {
			currentY = *predictedSlopeY;
		}
		PlayerBlockCollisionState playerState = {
			.m_lastPos = lastPos,
			.m_pos = CCPoint(pos.x, currentY),
			.m_yVelocity = yVelocity,
			.m_lastSnappedBlock = player->m_objectSnappedTo,
			.m_lastSnappedOffsetX = player->m_snapDistance,
			.m_isUpsideDown = predictedUpsideDown,
			.m_platformerXVelocity = player->m_isPlatformer ? player->m_platformerXVelocity : 0.0,
			.m_effectMode = physics::PredictedMode::fromPlayer(player),
		};
		playerState.m_groundYVelocity = player->m_groundYVelocity;

		if (!collideWithBlocks(player, playerState, predictsStaticSlope, tickPhysicsDt)) return std::nullopt;
		if (leftBoundPlatformerClamp) {
			playerState.m_pos.x = -30.0f;
			playerState.m_platformerXVelocity = 0.0;
			playerState.m_platformerXVelocityChanged = true;
		}
		double finalGroundYVelocity = playerState.m_hasBlockGroundYVelocity ?
			playerState.m_blockGroundYVelocity : slopeGroundYVelocity;
		return CollidedYResult{playerState.m_pos.y, playerState.m_yVelocity, slopeContact, slopeIsOnGround, slopeSafeGraze,
			slopeContact && slopePushUp, slopeContact && !slopeDontHitGround && !slopeWrongSide,
			slopeContact && slopeFlying,
			slopeContact && hasSlopeVelocity, slopeVelocity, slopeContact ? slopeObject : nullptr,
			slopeWasOn, slopeLastYVelocity, finalGroundYVelocity, slopeTickDelta,
			slopeContact && hasSlopeRotation ? slopeRotationTarget : 0.0f,
			wouldDestroy, wouldDamage, damageIgnored,
			playerState.m_pos.x, playerState.m_platformerXVelocity, playerState.m_platformerXVelocityChanged,
			playerState.m_gravityFlipped, playerState.m_isUpsideDown,
			playerState.m_didHitHead, playerState.m_isJumping, playerState.m_onGround,
			playerState.m_canJumpCleared, playerState.m_jumpFlagsCleared,
			playerState.m_touchedHazard, playerState.m_hazardID, playerState.m_hazardWouldDestroy,
			playerState.m_hazardWouldDamage, playerState.m_hazardDamageIgnored, playerState.m_activatedEffectIgnored,
			playerState.m_unsupportedEffect, playerState.m_unsupportedEffectID, playerState.m_unsupportedEffectType,
			playerState.m_effectVelocitySet, playerState.m_effectYVelocity, playerState.m_effectGravityFlip,
			playerState.m_effectUpsideDown, playerState.m_effectJumpStarted, playerState.m_effectOnGround,
			playerState.m_effectCanJumpCleared, playerState.m_effectObjectID,
			playerState.m_effectDashActive, playerState.m_effectDashX, playerState.m_effectDashY,
			playerState.m_effectDashAngle, playerState.m_effectDashStartTime, playerState.m_effectDashRingID,
			outOfBoundsWouldDestroy, playerState.m_effectModeChanged, playerState.m_effectMode,
			playerState.m_effectTeleport, playerState.m_effectTeleportX, playerState.m_effectTeleportY,
			playerState.m_effectTeleportObjectID, playerState.m_touchedBlock};
	}

	std::optional<CollisionPrediction> getCollidedYDisplacement(
		PlayerObject* player, double yDisp, float scaledDt, float physicsDt, float tickPhysicsDt,
		std::optional<double> platformerXDisplacement, std::optional<bool> upsideDownOverride,
		PredictedPlayerFlags const* predictedFlags, physics::PredictedMode const* predictedMode,
		std::optional<double> predictedYVelocity) {
		PredictedModeScope modeScope(predictedMode);
		g_diagnosticPredictionIsPress[player->isPlayer1() ? 0 : 1] = g_diagnosticInputIsPress;
		if (player->m_isSideways) {
			// [sideways prediction] yDisp is displacement along the tracked movement
			// axis (world X); physics::getXDisplacement is the perpendicular component.
			float perpendicular = static_cast<float>(physics::getXDisplacement(player, physicsDt));
			double axisVelocity = predictedYVelocity.value_or(physics::advanceYVelocity(
				player, player->m_yVelocity, scaledDt, false, upsideDownOverride, predictedMode));
			return getCollidedYSideways(
				player, player->getPosition(), yDisp, perpendicular, axisVelocity, tickPhysicsDt,
				upsideDownOverride, predictedFlags);
		}
		float xOffset = static_cast<float>(platformerXDisplacement.value_or(
			physics::getXDisplacement(player, physicsDt)));
		float yOffset = static_cast<float>(yDisp);

		CCPoint lastPos = player->getPosition();
		CCPoint pos = lastPos + CCPoint(xOffset, yOffset);
		double yVelocity = predictedYVelocity.value_or(physics::advanceYVelocity(
			player, player->m_yVelocity, scaledDt, false, upsideDownOverride, predictedMode));

		auto collidedY = getCollidedY(
			player, lastPos, pos, yVelocity, tickPhysicsDt, upsideDownOverride, predictedFlags);
		if (!collidedY) return std::nullopt;

		// this minimizes floating point errors since yDisp is a double but positions are floats
		CollisionPrediction prediction;
		prediction.yDisplacement = (collidedY->y == pos.y) ? yDisp : collidedY->y - lastPos.y;
		prediction.xDisplacement = collidedY->platformerXVelocityChanged ? collidedY->x - lastPos.x : xOffset;
		if (player->m_isPlatformer) {
			prediction.platformerXVelocity = collidedY->platformerXVelocity;
			prediction.platformerXVelocityChanged = collidedY->platformerXVelocityChanged;
		}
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
		prediction.slopeWouldDestroy = collidedY->slopeWouldDestroy;
		prediction.slopeWouldDamage = collidedY->slopeWouldDamage;
		prediction.slopeDamageIgnored = collidedY->slopeDamageIgnored;
		prediction.predictedGravityFlipped = collidedY->gravityFlipped;
		prediction.predictedUpsideDown = collidedY->predictedUpsideDown;
		prediction.blockDidHitHead = collidedY->didHitHead;
		prediction.blockIsJumping = collidedY->isJumping;
		prediction.blockOnGround = collidedY->onGround;
		prediction.blockCanJumpCleared = collidedY->canJumpCleared;
		prediction.blockJumpFlagsCleared = collidedY->jumpFlagsCleared;
		prediction.blockTouchedHazard = collidedY->touchedHazard;
		prediction.blockHazardID = collidedY->hazardID;
		prediction.blockHazardWouldDestroy = collidedY->hazardWouldDestroy;
		prediction.blockHazardWouldDamage = collidedY->hazardWouldDamage;
		prediction.blockHazardDamageIgnored = collidedY->hazardDamageIgnored;
		prediction.outOfBoundsWouldDestroy = collidedY->outOfBoundsWouldDestroy;
		prediction.blockActivatedEffectIgnored = collidedY->activatedEffectIgnored;
		prediction.blockUnsupportedEffect = collidedY->unsupportedEffect;
		prediction.blockUnsupportedEffectID = collidedY->unsupportedEffectID;
		prediction.blockUnsupportedEffectType = collidedY->unsupportedEffectType;
		prediction.effectVelocitySet = collidedY->effectVelocitySet;
		prediction.effectYVelocity = collidedY->effectYVelocity;
		prediction.effectGravityFlip = collidedY->effectGravityFlip;
		prediction.effectUpsideDown = collidedY->effectUpsideDown;
		prediction.effectJumpStarted = collidedY->effectJumpStarted;
		prediction.effectOnGround = collidedY->effectOnGround;
		prediction.effectCanJumpCleared = collidedY->effectCanJumpCleared;
		prediction.effectObjectID = collidedY->effectObjectID;
		prediction.effectDashActive = collidedY->effectDashActive;
		prediction.effectDashX = collidedY->effectDashX;
		prediction.effectDashY = collidedY->effectDashY;
		prediction.effectDashAngle = collidedY->effectDashAngle;
		prediction.effectDashStartTime = collidedY->effectDashStartTime;
		prediction.effectDashRingID = collidedY->effectDashRingID;
		prediction.effectModeChanged = collidedY->effectModeChanged;
		prediction.effectMode = collidedY->effectMode;
		prediction.effectTeleport = collidedY->effectTeleport;
		prediction.effectTeleportX = collidedY->effectTeleportX;
		prediction.effectTeleportY = collidedY->effectTeleportY;
		prediction.effectTeleportObjectID = collidedY->effectTeleportObjectID;
		if (collidedY->gravityFlipped) {
			// final predicted velocity after the whole ordered block sequence
			prediction.blockFlipYVelocity = collidedY->yVelocity;
		}
		if (collidedY->touchedBlock) {
			prediction.postCollisionYVelocity = collidedY->yVelocity;
			prediction.blockTouched = collidedY->touchedBlock;
		}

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
		auto* sipFields = static_cast<SIPlayerObject*>(player)->m_fields.self();
		if (sipFields->m_debugCorrectionActive && predictedY && !player->m_isDead &&
			!player->m_wasTeleported && predictedY->y != actualY) {
			int playerNumber = player->isPlayer1() ? 1 : 2;
			log::debug(
				"collision mismatch p{}: gamemode={}, level={}, size={}, vehicleSize={}, input={}, predicted y: {}, actual y: {}, pre-collisions y: {}, last tick y: {}, "
				"slopeContact={}, pushUp={}, hitGround={}, flying={}, predictedVel={}",
				playerNumber, collisions::playerGamemode(player), player->m_isPlatformer ? "platformer" : "classic",
				collisions::vehicleSizeName(player),
				player->m_vehicleSize,
				collisions::g_diagnosticPredictionIsPress[player->isPlayer1() ? 0 : 1] ? "press" : "release",
				predictedY->y, actualY, pos.y, lastPos.y, predictedY->slopeContact,
				predictedY->slopePushUp, predictedY->slopeHitGround, predictedY->slopeFlying,
				predictedY->yVelocity);
		}

		return result;
	}
};

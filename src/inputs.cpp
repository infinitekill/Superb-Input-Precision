#define GEODE_DEFINE_EVENT_EXPORTS

#include <Geode/modify/GJBaseGameLayer.hpp>
#include <Geode/modify/PlayLayer.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <initializer_list>
#include <optional>
#include <utility>
#include <vector>

#include "../include/InputQueue.hpp"
#include "Collisions.hpp"
#include "Config.hpp"
#include "Physics.hpp"
#include "Prelude.hpp"
#include "SIPlayerObject.hpp"
#include "Watermark.hpp"

using namespace subtickinputs;

namespace {
	#ifdef GEODE_IS_WINDOWS
	// [moving-platform prediction] ask the game's own GroupCommandObject2::step on a copy.
	// this covers the current command's easing type, speed, and direction without reimplementing it.
	static std::optional<CCPoint> getPredictedMovingGroundDelta(
		GJEffectManager* manager, GJBaseGameLayer* layer, GameObject* ground, float physicsDt) {
		return collisions::getPredictedObjectDelta(manager, layer, ground, physicsDt);
	}
	#endif

	// what vanilla used for this frame, captured when getModifiedDelta runs
	struct FrameInfo {
		double m_realStart; // m_timestamp, vanilla sets it to the previous frame's clock read
		double m_realEnd;	// clock read at the start of this frame
		double m_delta;		// what getModifiedDelta returned
		float m_timeWarp;
		float m_timeScale;	 // what cocos scaled this frame's dt by, timeWarp * game speed
		int m_tickIndex = 0; // ticks already run this frame (or this re-run), not since the level started
		std::optional<double> m_lastTickEnd = std::nullopt; // where the last tick ended, carried into a timewarp re-run
	};

	// one tick's timing, for placing inputs within it and for the player physics
	struct TickInfo {
		double m_realDt;   // realtime tick length, what input hz is relative to
		float m_physicsDt; // gametime, what PlayerObject::update gets
		double m_start;	   // where the tick starts on the input timestamp clock
		double m_end;	   // where it ends on that clock

		double getDuration() const {
			return m_end - m_start;
		}

		double getRatioFromTimestamp(double timestamp) const {
			return (timestamp - m_start) / getDuration();
		}

		double getTimestampFromRatio(double ratio) const {
			return m_start + (ratio * getDuration());
		}
	};

	// input timestamps are realtime, while m_timestamp is a mix of realtime and gametime,
	// set to the previous frame's clock read then advanced by each tick's gametime
	// which speedhack, timewarp, and the rounding to whole ticks stretch or shrink
	// so the frame's real span is captured before that and split across its ticks instead
	class FrameTiming {
		public:
		static void beginFrame() {
			// vanilla re-runs update for the leftover ticks when timewarp changes mid frame
			// by which point m_timestamp is already this frame's clock read
			// so the outer frame is kept to carry its leftover span
			m_outerFrame = m_inFrameUpdate ? m_frameInfo : std::nullopt;
			m_frameInfo.reset();
			m_inFrameUpdate = true;
		}

		static void endFrame() {
			m_inFrameUpdate = false;
			m_frameInfo.reset();
			m_outerFrame.reset();
		}

		static void setFrameInfo(FrameInfo frameInfo) {
			if (!m_inFrameUpdate) return;

			bool isRerun = m_outerFrame.has_value() && m_outerFrame->m_lastTickEnd.has_value();
			if (isRerun) {
				frameInfo.m_realStart = *m_outerFrame->m_lastTickEnd;
				frameInfo.m_realEnd = m_outerFrame->m_realEnd;
			}

			m_frameInfo = frameInfo;
		}

		static void advanceTick(float tickDt) {
			if (!m_frameInfo.has_value()) return;

			// remembered for a timewarp re-run, see beginFrame
			auto tickInfo = getTickInfoFromFrame(*m_frameInfo, tickDt);
			m_frameInfo->m_lastTickEnd = tickInfo.m_end;

			m_frameInfo->m_tickIndex++;
		}

		static TickInfo getTickInfo(PlayLayer* playLayer, float tickDt) {
			if (!m_frameInfo.has_value()) {
				return {
					.m_realDt = tickDt,
					.m_physicsDt = 60.0f * tickDt,
					.m_start = playLayer->m_timestamp,
					.m_end = playLayer->m_timestamp + tickDt,
				};
			}

			return getTickInfoFromFrame(*m_frameInfo, tickDt);
		}

		private:
		// only set once getModifiedDelta runs inside update, which vanilla skips while paused or not started
		static inline std::optional<FrameInfo> m_frameInfo;
		static inline std::optional<FrameInfo> m_outerFrame; // the frame a timewarp re-run continues from
		static inline bool m_inFrameUpdate = false;

		// tickDt is vanilla's frameDelta / timeWarp / tickCount cast to float
		// which loses precision, still includes game speed, and isn't what the player physics use under timewarp
		// so vanilla's exact calculations are used when the tick count is known
		static TickInfo getTickInfoFromFrame(const FrameInfo& frameInfo, float tickDt) {
			std::optional<int> tickCount = getFrameTickCount(frameInfo, tickDt);

			float timeScale = frameInfo.m_timeScale > 0.0f ? frameInfo.m_timeScale : frameInfo.m_timeWarp;

			double realDt;
			float physicsDt;
			if (tickCount.has_value()) {
				double frameDelta = frameInfo.m_delta;
				realDt = frameDelta / timeScale / *tickCount;
				physicsDt = static_cast<float>(frameDelta * 60.0 / *tickCount);
			} else {
				realDt = tickDt * frameInfo.m_timeWarp / timeScale;
				physicsDt = static_cast<float>(tickDt * frameInfo.m_timeWarp * 60.0);
			}

			double frameSpan = frameInfo.m_realEnd - frameInfo.m_realStart;
			bool canUseFrameSpan = frameSpan > 0.0 && tickCount.has_value();
			double tickDuration = canUseFrameSpan ? frameSpan / *tickCount : realDt;
			double tickStart = frameInfo.m_realStart + (frameInfo.m_tickIndex * tickDuration);

			return {
				.m_realDt = realDt,
				.m_physicsDt = physicsDt,
				.m_start = tickStart,
				.m_end = tickStart + tickDuration,
			};
		}

		// vanilla doesn't store its tick count and tps bypasses change it
		// so it's worked out from the dt processCommands gets, which vanilla computes as delta / timeWarp / ticks
		static std::optional<int> getFrameTickCount(const FrameInfo& frameInfo, float tickDt) {
			double realFrameDelta = frameInfo.m_delta / frameInfo.m_timeWarp;
			int tickCountThisFrame = std::max(1, static_cast<int>(std::round(realFrameDelta / tickDt)));

			bool tickCountMatches = static_cast<float>(realFrameDelta / tickCountThisFrame) == tickDt;

			// can't think of anything that would actually cause this to happen
			if (!tickCountMatches) {
				static bool s_warned = false;
				if (!s_warned) {
					log::warn("tick count not found: delta {}, timeWarp {}, tickDt {}, guessed tickCount {}",
						frameInfo.m_delta, frameInfo.m_timeWarp, tickDt, tickCountThisFrame);
					s_warned = true;
				}
				return std::nullopt;
			}

			return tickCountThisFrame;
		}
	};
} // namespace

static void processInputs(float dt, bool processEntireQueue);

class $modify(GJBaseGameLayer) {
	static void onModify(auto& self) {
		(void) self.setHookPriority("GJBaseGameLayer::processQueuedButtons", Priority::Replace);
	}

	// the main thing
	void processQueuedButtons(float dt, bool clearInputQueue) {
		if (useVanilla() || dt <= 0.0f) {
			if (useVanilla() && config::debugModeEnabled) {
				// vanilla consumes these at tick-start timing; releases count as inputs too
				for (const auto& input : this->m_queuedButtons) {
					collisions::setDiagnosticInputIsPress(input.m_isPush);
				}
			}
			GJBaseGameLayer::processQueuedButtons(dt, clearInputQueue);
			return;
		}

		// the original isn't called after this, since it
		// could take inputs sip deferred to a later tick
		// also clearInputQueue (with COS enabled, as is the case) is true only on the last tick of the frame
		processInputs(dt, clearInputQueue);
	}

	void update(float dt) {
		FrameTiming::beginFrame();
		GJBaseGameLayer::update(dt);
		FrameTiming::endFrame();
	}

	double getModifiedDelta(float dt) {
		double delta = GJBaseGameLayer::getModifiedDelta(dt);

		FrameTiming::setFrameInfo({
			.m_realStart = this->m_timestamp,
			.m_realEnd = utils::getInputTimestamp(),
			.m_delta = delta,
			.m_timeWarp = this->m_gameState.m_timeWarp,
			.m_timeScale = CCDirector::sharedDirector()->getScheduler()->getTimeScale(),
		});

		return delta;
	}

	void processCommands(float dt, bool isHalfTick, bool isLastTick) {
		GJBaseGameLayer::processCommands(dt, isHalfTick, isLastTick);
		FrameTiming::advanceTick(dt);
	}
};

class $modify(PlayLayer) {
	bool init(GJGameLevel* level, bool dontCreateObjects) {
		if (!PlayLayer::init(level, dontCreateObjects)) return false;

		if (config::modEnabled) config::applyClickSettings(this);
		return true;
	}

	void resetLevel() {
		PlayLayer::resetLevel();

		if (config::modEnabled) config::applyClickSettings(this);

		s_usedSubtickInputs = false;
		s_usedVelocityUnrounding = false;

		for (PlayerObject* player : {this->m_player1, this->m_player2}) {
			if (!player) continue;

			auto& playerFields = static_cast<SIPlayerObject*>(player)->m_fields;
			playerFields->m_yVelAdjustment = 0.0;
			playerFields->m_yDispAdjustment = 0.0;
			playerFields->m_xVelAdjustment = 0.0;
			playerFields->m_xDispAdjustment = 0.0;
			playerFields->m_predSlopeValid = false;
		}
	}

	void pauseGame(bool unfocused) {
		PlayLayer::pauseGame(unfocused);
	}

	void resume() {
		PlayLayer::resume();
	}
};

static double quantizeRatio(double ratio, double inputSamplesPerTick) {
	if (config::instantInputsEnabled) return ratio;
	if (inputSamplesPerTick <= 1.0) return 0.0;
	return std::floor(ratio * inputSamplesPerTick) / inputSamplesPerTick;
}

namespace {
	// everything processInputs tracks for one player over one tick
	struct PlayerTickState {
		PlayerObject* m_player;
		SIPlayerObject::Fields* m_playerFields;
		float m_physicsDt; // what PlayerObject::update receives
		float m_scaledDt;  // what PlayerObject::update passes to updateJump

		double m_accurateVel = 0.0;	  // y velocity at m_lastRatio, as if inputs happened mid-tick
		double m_accurateYDisp = 0.0; // y displacement up to m_lastRatio, same idea, includes collisions
		// [platformer X correction] platformer movement is primarily horizontal.
		double m_accurateXVel = 0.0;
		physics::PlatformerXState m_platformerX;
		double m_accurateXDisp = 0.0;
		double m_preXDisp = 0.0;
		double m_liveXBeforeInput = 0.0;
		bool m_isPlatformer = false;
		double m_lastRatio = 0.0;
		// true when collision prediction was incomplete this tick (timing stays best-effort subtick)
		bool m_predictionIncomplete = false;
		std::optional<CCPoint> m_predictedMovingGroundDelta;
		bool m_ridingPredictedMovingGround = false;
		bool m_predictedSlopeOnGround = false;
		bool m_predictedSlopeIsOnGround = false;
		bool m_predictedSlopeGroundedSinceLastFlip = false;
		bool m_predictedSlopeSafeGraze = false;
		bool m_predictedSlopePushUp = false;
		bool m_predictedSlopeHitGround = false;
		bool m_predictedSlopeFlying = false;
		bool m_predictedSlopeWouldDestroy = false;
		bool m_predictedSlopeWouldDamage = false;
		bool m_predictedSlopeDamageIgnored = false;
		bool m_predictedGravityFlipped = false;
		bool m_predictedDidHitHead = false;
		bool m_predictedIsJumping = false;
		bool m_predictedOnGround = true;
		bool m_predictedCanJumpCleared = false;
		bool m_predictedJumpFlagsCleared = false;
		bool m_predictedHazardContact = false;
		bool m_predictedHazardWouldDestroy = false;
		bool m_predictedHazardWouldDamage = false;
		bool m_predictedHazardDamageIgnored = false;
		bool m_predictedActivatedEffectIgnored = false;
		bool m_predictedUnsupportedEffect = false;
		bool m_predictedDashActive = false;
		double m_predictedDashX = 0.0;
		double m_predictedDashY = 0.0;
		double m_predictedDashAngle = 0.0;
		double m_predictedDashStartTime = 0.0;
		int m_predictedDashRingID = 0;
		bool m_predictedTeleportActive = false;
		double m_predictedTeleportX = 0.0;
		double m_predictedTeleportY = 0.0;
		int m_predictedTeleportObjectID = 0;
		CCPoint m_tickStartPos;
		std::optional<bool> m_upsideDownOverride;
		std::optional<physics::PredictedMode> m_modeOverride;
		std::optional<collisions::PredictedPlayerFlags> m_predictedFlags;
		std::optional<double> m_predictedSlopeVelocity;
		std::optional<collisions::CollisionPrediction> m_slopePrediction;

		// captured right before each input
		double m_preVel = 0.0;
		double m_preDisp = 0.0; // what a full tick of displacement would have been before the input
		float m_prePos = 0.0f;

		PlayerTickState(PlayerObject* player, const TickInfo& tickInfo)
			: m_player(player),
			  m_playerFields(player ? static_cast<SIPlayerObject*>(player)->m_fields.self() : nullptr),
			  m_physicsDt(tickInfo.m_physicsDt),
			  m_scaledDt(tickInfo.m_physicsDt * 0.9f) {
			if (!m_player) return;
			// Collision diagnostics run after PlayerObject::update, so reset the flag at
			// the start of each tick rather than at the end of the player update.
			m_playerFields->m_debugCorrectionActive = false;
			m_tickStartPos = m_player->getPosition();

			// apply the velocity correction carried over from last tick before anything reads it
			// unless something else changed the velocity since the prediction was calculated
			double& yVelAdjustment = m_playerFields->m_yVelAdjustment;
			if (yVelAdjustment != 0.0) {
				constexpr double TOLERANCE = 1e-6;
				double predictedYVel = m_playerFields->m_predictedYVel;
				double actualYVel = m_player->m_yVelocity;

				bool matchesPrediction = std::abs(actualYVel - predictedYVel) < TOLERANCE;
				if (matchesPrediction) {
					m_player->m_yVelocity += yVelAdjustment;
					m_playerFields->m_debugCorrectionActive = true;
				}

				if (config::debugModeEnabled) {
					log::debug("{} m_yVelAdjustment: {}, predicted velocity: {}, actual velocity: {}",
						matchesPrediction ? "applied" : "dropped", yVelAdjustment, predictedYVel, actualYVel);
				}

				yVelAdjustment = 0.0;
			}

			m_isPlatformer = m_player->m_isPlatformer;
			if (m_isPlatformer) {
				double& xVelAdjustment = m_playerFields->m_xVelAdjustment;
				if (xVelAdjustment != 0.0) {
					constexpr double TOLERANCE = 1e-6;
					double predictedXVel = m_playerFields->m_predictedXVel;
					double actualXVel = m_player->m_platformerXVelocity;
					bool matchesPrediction = std::abs(actualXVel - predictedXVel) < TOLERANCE;
					if (matchesPrediction) {
						m_player->m_platformerXVelocity += xVelAdjustment;
						m_playerFields->m_debugCorrectionActive = true;
					}
					if (config::debugModeEnabled) {
						log::debug("{} m_xVelAdjustment: {}, predicted velocity: {}, actual velocity: {}",
							matchesPrediction ? "applied" : "dropped", xVelAdjustment, predictedXVel, actualXVel);
					}
					xVelAdjustment = 0.0;
				}
				m_accurateXVel = m_player->m_platformerXVelocity;
				m_platformerX = physics::PlatformerXState::fromPlayer(m_player);
			}

			m_accurateVel = m_player->m_yVelocity;
			if (!m_player->m_isOnSlope || m_player->m_isDead || m_player->m_wasTeleported) {
				m_playerFields->m_predSlopeValid = false;
			}

			// [moving-platform prediction] compute the upcoming tick's platform delta from the
			// game's own move command before move actions run. only normal, unlocked commands.
			if (m_player->m_lastGroundObject && (m_player->m_isOnGround || m_player->m_touchingGround) &&
				m_player->isInBasicMode() && m_player->m_gameLayer && m_player->m_gameLayer->m_effectManager) {
				GameObject* ground = m_player->m_lastGroundObject;
				CCPoint realPos = ground->getRealPosition();
				const CCPoint& lastPos = ground->getLastPosition();

				// Do not require the platform to have moved on the previous tick.
				// A resting platform can start moving this tick, and SIP must carry
				// that upcoming delta too; the command itself tells us what is due.
				if (ground->m_groups) {
					#ifdef GEODE_IS_WINDOWS
					m_predictedMovingGroundDelta = getPredictedMovingGroundDelta(
						m_player->m_gameLayer->m_effectManager, m_player->m_gameLayer, ground, m_physicsDt);
					if (m_predictedMovingGroundDelta) m_ridingPredictedMovingGround = true;
					#endif
				}
			}

			// [moving-platform probe] log the platform's state at input-processing time.
			// this tells us whether getRealPosition() is the old or upcoming tick position
			if (config::debugModeEnabled && m_player->m_lastGroundObject &&
				(m_player->m_isOnGround || m_player->m_touchingGround)) {
				GameObject* ground = m_player->m_lastGroundObject;
				CCPoint groundPos = ground->getPosition();
				CCPoint realPos = ground->getRealPosition();
				const CCPoint& lastPos = ground->getLastPosition();

				if (realPos.x != lastPos.x || realPos.y != lastPos.y || m_predictedMovingGroundDelta) {
					int playerNumber = m_player->isPlayer1() ? 1 : 2;
					log::debug(
						"moving ground before input p{}: t={}, physicsDt={}, playerPos=({}, {}), yVel={}, "
						"groundYVel={}, onGround={}, touchingGround={}, groundPos=({}, {}), realPos=({}, {}), "
						"lastPos=({}, {})",
						playerNumber, m_player->m_totalTime, m_physicsDt, m_player->getPositionX(),
						m_player->getPositionY(), m_player->m_yVelocity, m_player->m_groundYVelocity,
						m_player->m_isOnGround, m_player->m_touchingGround, groundPos.x, groundPos.y, realPos.x,
						realPos.y, lastPos.x, lastPos.y);

					// [moving-platform probe] also expose move commands that target this object's group.
					// their current deltas may let SIP predict the next tick without waiting for move actions.
					if (ground->m_groups && m_player->m_gameLayer && m_player->m_gameLayer->m_effectManager) {
						if (m_predictedMovingGroundDelta) {
							log::debug("predicted ground command delta p{}: dx={}, dy={}", playerNumber,
								m_predictedMovingGroundDelta->x, m_predictedMovingGroundDelta->y);
						}

						for (const auto& command :
							m_player->m_gameLayer->m_effectManager->m_groupCommandVector) {
							if (command.m_finished || command.m_disabled) continue;

							bool targetsGround = false;
							for (int i = 0; i < ground->m_groupCount; ++i) {
								if ((*ground->m_groups)[i] == command.m_targetGroupID) {
									targetsGround = true;
									break;
								}
							}

							if (targetsGround) {
								log::debug(
									"ground move command p{}: group={}, type={}, delta=({}, {}), current=({}, {}), "
									"time={}/{}, moveMod=({}, {})",
									playerNumber, command.m_targetGroupID, command.m_commandType, command.m_deltaX,
									command.m_deltaY, command.m_currentXOffset, command.m_currentYOffset,
									command.m_deltaTime, command.m_duration, command.m_moveModX, command.m_moveModY);
							}
						}
					}
				}
			}

			m_playerFields->m_vanillaInputPos = m_player->getPosition();
			m_playerFields->m_subtickInputPos = m_playerFields->m_vanillaInputPos;
		}

		void advanceToInput(double ratio, bool isJumpPress) {
			m_preVel = m_player->m_yVelocity;
			m_preDisp = physics::getYDisplacement(m_player, m_scaledDt, m_physicsDt, m_upsideDownOverride,
				m_modeOverride ? &*m_modeOverride : nullptr);
			m_prePos = physics::getMovementAxisPos(m_player);
			if (m_isPlatformer) {
				auto preview = m_platformerX;
				m_preXDisp = physics::advancePlatformerXVelocity(m_player, preview, m_scaledDt,
					m_modeOverride ? &*m_modeOverride : nullptr) * m_physicsDt;
				m_liveXBeforeInput = m_player->m_platformerXVelocity;
			}
			if (m_predictedDashActive) {
				// PlayerObject::update ignores normal Y integration while dashing.
				m_preVel = 0.0;
				m_preDisp = m_isPlatformer ? m_predictedDashY * m_scaledDt :
					m_predictedDashY * physics::getXDisplacement(m_player, m_physicsDt);
				if (m_isPlatformer) {
					m_preXDisp = m_predictedDashX * m_scaledDt;
					m_liveXBeforeInput = m_predictedDashX;
				}
			}

			double segment = ratio - m_lastRatio;
			float segmentDt = static_cast<float>(m_scaledDt * segment);
			float elapsedPhysicsDt = static_cast<float>(m_physicsDt * ratio);

			// Advance the predicted velocity to the input boundary before predicting
			// collisions. The collision pass must see the velocity that exists at the
			// input time, not the tick-start live velocity. Dashing is handled by the
			// existing explicit dash path below and keeps its special integration.
			std::optional<double> collisionYVelocity;
			bool slopeSetVelocity = false;
			if (!m_predictedDashActive) {
				m_accurateVel = physics::advanceYVelocity(
					m_player, m_accurateVel, segmentDt, true, m_upsideDownOverride,
					m_modeOverride ? &*m_modeOverride : nullptr);
				collisionYVelocity = m_accurateVel;
				slopeSetVelocity = true;
			}

			// Carry for every segment during which the player is still riding the
			// predicted moving surface, not only before the first input. A no-op
			// press/release must not turn the remainder of the tick ballistic while
			// the real player remains supported. applyInputResult clears this only
			// when the input actually leaves the ground.
			bool groundCarryThisInput =
				m_ridingPredictedMovingGround && m_predictedMovingGroundDelta.has_value();
			if (groundCarryThisInput) {
				m_accurateYDisp += segment * m_predictedMovingGroundDelta->y;
			}
			if (!groundCarryThisInput) {
				m_accurateYDisp += segment * m_preDisp;
				if (m_isPlatformer) {
					double predictedXVel =
						physics::advancePlatformerXVelocity(m_player, m_platformerX, segmentDt,
							m_modeOverride ? &*m_modeOverride : nullptr);
					m_accurateXDisp += predictedXVel * (m_physicsDt * segment);
					m_accurateXVel = predictedXVel;
				}

				auto collision =
					collisions::getCollidedYDisplacement(
						m_player, m_accurateYDisp, segmentDt, elapsedPhysicsDt, m_physicsDt,
						m_isPlatformer ? std::optional<double>(m_accurateXDisp) : std::nullopt,
						m_upsideDownOverride, m_predictedFlags ? &*m_predictedFlags : nullptr,
						m_modeOverride ? &*m_modeOverride : nullptr, collisionYVelocity);
				if (collision) {
					if (collision->blockTouched) {
						auto* pf = m_playerFields;
						pf->m_touchedBlock = collision->blockTouched;
						pf->m_touchedBlockRect = collision->blockTouched->getObjectRect();
						pf->m_touchedBlockInputRatio = ratio;
						pf->m_touchedBlockPushedYAtInput = collision->yDisplacement - m_accurateYDisp;
						pf->m_touchedBlockIsOnHeadSide =
							pf->m_touchedBlockPushedYAtInput * m_player->flipMod() < 0.0;
					}
					m_accurateYDisp = collision->yDisplacement;
					if (collision->postCollisionYVelocity) {
						m_accurateVel = *collision->postCollisionYVelocity;
						slopeSetVelocity = true;
					}
					if (m_isPlatformer) {
						m_accurateXDisp = collision->xDisplacement;
						if (collision->platformerXVelocityChanged && collision->platformerXVelocity) {
							m_accurateXVel = *collision->platformerXVelocity;
							m_platformerX.xVel = *collision->platformerXVelocity;
						}
					}
					if (collision->slopeContact) {
						m_slopePrediction = *collision;
						if (m_isPlatformer) {
							m_platformerX.hasPredictedSlope = true;
							m_platformerX.predictedSlopeAngleRadians = collision->slopeAngle;
						}
					} else {
						m_slopePrediction.reset();
						if (m_isPlatformer) m_platformerX.hasPredictedSlope = false;
					}
					m_predictedHazardContact = collision->blockTouchedHazard;
					m_predictedHazardWouldDestroy = collision->blockHazardWouldDestroy;
					m_predictedHazardWouldDamage = collision->blockHazardWouldDamage;
					m_predictedHazardDamageIgnored = collision->blockHazardDamageIgnored;
					m_predictedActivatedEffectIgnored = collision->blockActivatedEffectIgnored;
					m_predictedUnsupportedEffect = collision->blockUnsupportedEffect;
					if (config::debugModeEnabled) {
						if (collision->blockTouchedHazard) {
							log::debug("predicted non-solid outcome p{}: hazard=true, object={}, wouldDestroy={}, wouldDamage={}, damageIgnored={}",
								m_player->isPlayer1() ? 1 : 2, collision->blockHazardID,
								collision->blockHazardWouldDestroy, collision->blockHazardWouldDamage,
								collision->blockHazardDamageIgnored);
						}
						if (collision->outOfBoundsWouldDestroy) {
							log::debug("predicted out-of-bounds death p{}: second consecutive out-of-bounds tick",
								m_player->isPlayer1() ? 1 : 2);
						}
						if (collision->blockActivatedEffectIgnored) {
							log::debug("predicted non-solid outcome p{}: alreadyActivatedIgnored=true",
								m_player->isPlayer1() ? 1 : 2);
						}
						if (collision->blockUnsupportedEffect) {
							log::debug("predicted non-solid outcome p{}: unsupportedEffect=true, object={}, type={}",
								m_player->isPlayer1() ? 1 : 2, collision->blockUnsupportedEffectID,
								collision->blockUnsupportedEffectType);
						}
					}
					if (collision->effectVelocitySet) {
						// [jump-pad prediction] bumpPlayer -> propellPlayer writes the new Y velocity
						// during collision processing, so the remainder of this predicted tick uses it.
						m_accurateVel = collision->effectYVelocity;
						slopeSetVelocity = true;
						m_predictedIsJumping = collision->effectJumpStarted;
						m_predictedOnGround = collision->effectOnGround;
						m_predictedCanJumpCleared = collision->effectCanJumpCleared;
						collisions::PredictedPlayerFlags flags;
						flags.isJumping = m_predictedIsJumping;
						flags.onGround = m_predictedOnGround;
						flags.holdingJump = m_player->buttonDown(PlayerButton::Jump);
						flags.canJump = !m_predictedCanJumpCleared;
						m_predictedFlags = flags;
						m_predictedSlopeOnGround = false;
						m_predictedSlopeIsOnGround = false;
						m_predictedSlopeGroundedSinceLastFlip = false;
						m_predictedDashActive = collision->effectDashActive;
						m_predictedDashX = collision->effectDashX;
						m_predictedDashY = collision->effectDashY;
						m_predictedDashAngle = collision->effectDashAngle;
						m_predictedDashStartTime = collision->effectDashStartTime;
						m_predictedDashRingID = collision->effectDashRingID;
						if (collision->effectModeChanged) m_modeOverride = collision->effectMode;
						if (collision->effectGravityFlip) {
							m_upsideDownOverride = collision->effectUpsideDown;
							m_predictedGravityFlipped = true;
						}
						if (config::debugModeEnabled) {
							log::debug("predicted jump pad p{}: object={}, yVelocity={}, jumped={}, onGround={}",
								m_player->isPlayer1() ? 1 : 2, collision->effectObjectID,
								collision->effectYVelocity, m_predictedIsJumping, m_predictedOnGround);
							if (collision->effectGravityFlip) {
								log::debug("predicted effect gravity flip p{}: object={}, upsideDown={}",
									m_player->isPlayer1() ? 1 : 2, collision->effectObjectID,
									collision->effectUpsideDown);
							}
							if (collision->effectDashActive) {
								log::debug("predicted dash activation p{}: ring={}, dashX={}, dashY={}, angle={}, startTime={}",
									m_player->isPlayer1() ? 1 : 2, collision->effectDashRingID,
									collision->effectDashX, collision->effectDashY, collision->effectDashAngle,
									collision->effectDashStartTime);
							}
						}
					}
					if (collision->effectTeleport) {
						m_predictedTeleportActive = true;
						m_predictedTeleportX = collision->effectTeleportX;
						m_predictedTeleportY = collision->effectTeleportY;
						m_predictedTeleportObjectID = collision->effectTeleportObjectID;
						// teleportPlayer sets the player's position to the portal target before
						// returning. Rebase the accurate displacement at the real tick start,
						// then continue the remainder from the destination. The live player is
						// untouched here; this is only the shadow correction trajectory.
						if (m_player->m_isSideways) {
							m_accurateYDisp = collision->effectTeleportX - m_tickStartPos.x;
						} else {
							m_accurateYDisp = collision->effectTeleportY - m_tickStartPos.y;
						}
						if (m_isPlatformer) {
							m_accurateXDisp = collision->effectTeleportX - m_tickStartPos.x;
						}
						if (config::debugModeEnabled) {
							log::debug("predicted teleport p{}: object={}, destination=({}, {})",
								m_player->isPlayer1() ? 1 : 2, collision->effectTeleportObjectID,
								collision->effectTeleportX, collision->effectTeleportY);
						}
					}
					m_predictedSlopeSafeGraze = collision->slopeSafeGraze;
					m_predictedSlopePushUp = collision->slopePushUp;
					m_predictedSlopeHitGround = collision->slopeHitGround;
					m_predictedSlopeFlying = collision->slopeFlying;
					m_predictedSlopeWouldDestroy = collision->slopeWouldDestroy;
					m_predictedSlopeWouldDamage = collision->slopeWouldDamage;
					m_predictedSlopeDamageIgnored = collision->slopeDamageIgnored;
					if (config::debugModeEnabled &&
						(collision->slopeWouldDestroy || collision->slopeWouldDamage ||
						 collision->slopeDamageIgnored)) {
						log::debug("predicted slope outcome p{}: wouldDestroy={}, wouldDamage={}, damageIgnored={}",
							m_player->isPlayer1() ? 1 : 2, collision->slopeWouldDestroy,
							collision->slopeWouldDamage, collision->slopeDamageIgnored);
					}
					if (collision->slopeVelocity) m_predictedSlopeVelocity = collision->slopeVelocity;
					if (collision->slopeYVelocity) {
						m_accurateVel = *collision->slopeYVelocity;
						m_predictedSlopeOnGround = collision->slopeOnGround;
						m_predictedSlopeIsOnGround = collision->slopeIsOnGround;
						m_predictedSlopeGroundedSinceLastFlip = collision->slopeGroundedSinceLastFlip;
						slopeSetVelocity = true;
					}
					if (collision->predictedGravityFlipped) {
						m_predictedGravityFlipped = true;
						m_upsideDownOverride = collision->predictedUpsideDown;
						m_predictedDidHitHead = collision->blockDidHitHead;
						m_predictedIsJumping = collision->blockIsJumping;
						m_predictedOnGround = collision->blockOnGround;
						m_predictedCanJumpCleared = collision->blockCanJumpCleared;
						m_predictedJumpFlagsCleared = collision->blockJumpFlagsCleared;
						collisions::PredictedPlayerFlags flags;
						flags.isJumping = m_predictedIsJumping;
						flags.onGround = m_predictedOnGround;
						flags.holdingJump = m_predictedJumpFlagsCleared ?
							false : m_player->buttonDown(PlayerButton::Jump);
						flags.canJump = !m_predictedCanJumpCleared;
						m_predictedFlags = flags;
						m_predictedSlopeOnGround = false;
						m_predictedSlopeIsOnGround = false;
						m_predictedSlopeGroundedSinceLastFlip = false;
						if (config::debugModeEnabled) {
							log::debug(
								"predicted F-block gravity flip p{}: upsideDown={}, didHitHead={}, "
								"isJumping={}, onGround={}, canJumpCleared={}, jumpFlagsCleared={}",
								m_player->isPlayer1() ? 1 : 2, collision->predictedUpsideDown,
								m_predictedDidHitHead, m_predictedIsJumping,
								m_predictedOnGround, m_predictedCanJumpCleared,
								m_predictedJumpFlagsCleared);
						}
					}
					if (collision->blockFlipYVelocity) {
						// [F-block prediction] didHitHead/hardFlipGravity changes the velocity
						// used by the rest of this predicted tick.
						m_accurateVel = *collision->blockFlipYVelocity;
						slopeSetVelocity = true;
					}
					if (collision->groundBoostYVelocity) {
						// [ground-velocity boost] the post-collision checkCollisions state
						// launches with the clamped previous ground velocity and leaves the
						// ground; this overrides the ordinary hitGround velocity for the
						// remainder of the predicted tick.
						m_accurateVel = *collision->groundBoostYVelocity;
						slopeSetVelocity = true;
						m_predictedSlopeOnGround = false;
						m_predictedSlopeIsOnGround = false;
						m_predictedSlopeGroundedSinceLastFlip = false;
					}
				}
				else {
					// mark the prediction incomplete for diagnostics; best-effort subtick timing still continues
					m_predictionIncomplete = true;
				}
			}

			m_playerFields->m_vanillaInputPos = m_player->getPosition();

			// Always keep the input at its real sub-tick time. If collision prediction was
			// unavailable, the accumulator above is the best-effort uncollided trajectory.
			float xOffset = m_isPlatformer
				? static_cast<float>(m_accurateXDisp)
				: static_cast<float>(physics::getXDisplacement(m_player, elapsedPhysicsDt));
			float yOffset = static_cast<float>(m_accurateYDisp);
			CCPoint displacement =
				m_player->m_isSideways ? CCPoint(yOffset, xOffset) : CCPoint(xOffset, yOffset);
			m_playerFields->m_subtickInputPos = m_playerFields->m_vanillaInputPos + displacement;

			if (m_predictedDashActive) {
				m_accurateVel = m_isPlatformer ? m_predictedDashY : 0.0;
			} else if (!slopeSetVelocity) {
				m_accurateVel =
					physics::advanceYVelocity(m_player, m_accurateVel, segmentDt, true, m_upsideDownOverride,
						m_modeOverride ? &*m_modeOverride : nullptr);
			}
			m_lastRatio = ratio;

			static_cast<SIPlayerObject*>(m_player)->beginTrackingYVel(m_accurateVel);
		}

		void applyInputResult(double ratio, double rawRatio, double inputSamplesPerTick) {
			// vanilla explicitly does updateJump(0) but only for certain gamemodes
			// the checks avoid double calling for those gamemodes
			// apply the input at the sub-tick time even if collision prediction was degraded
			// An earlier predicted F-block hit can clear m_canJump before a later input in
			// this same tick. Do not apply the input's early jump state in that case.
			bool predictedCanJump = !m_predictedFlags || m_predictedFlags->canJump;
			if (predictedCanJump && !m_playerFields->m_updateJumpCalled) {
				m_player->updateJump(0.0f);
			}
			if (m_isPlatformer) {
				// Direct platformer left/right handling may change m_platformerXVelocity
				// immediately. If the live value changed, adopt the post-input velocity;
				// otherwise keep a velocity produced by the predicted side collision.
				double liveXVelNow = m_player->m_platformerXVelocity;
				if (liveXVelNow != m_liveXBeforeInput) {
					m_accurateXVel = liveXVelNow;
					m_platformerX.xVel = liveXVelNow;
				}
			}

			double postVel = m_player->m_yVelocity;
			double postDisp = physics::getYDisplacement(m_player, m_scaledDt, m_physicsDt, m_upsideDownOverride,
				m_modeOverride ? &*m_modeOverride : nullptr);

			// a teleport overwrites the position, so the movement from before the input doesn't count
			bool teleported = physics::getMovementAxisPos(m_player) != m_prePos;
			if (teleported) {
				m_accurateYDisp = 0.0;
				m_playerFields->m_predSlopeValid = false;
				m_ridingPredictedMovingGround = false;
				m_playerFields->m_touchedBlock = nullptr;
			}

			// Once the input leaves the ground, the remainder is ballistic. If the
			// player is still supported (e.g. a release/no-op on a moving platform),
			// keep carrying for the remaining input segments and the tick remainder.
			if (m_ridingPredictedMovingGround &&
				!m_player->m_isOnGround && !m_player->m_touchingGround) {
				m_ridingPredictedMovingGround = false;
			}

			m_accurateVel = static_cast<SIPlayerObject*>(m_player)->endTrackingYVel();
			if (m_predictedDashActive) m_accurateVel = m_isPlatformer ? m_predictedDashY : 0.0;

			if (config::debugModeEnabled) {
				int playerNumber = m_player->isPlayer1() ? 1 : 2;
				log::debug(
					"p{} preVel: {}, postVel: {}, preDisp: {}, postDisp: {}, teleported: {}, "
					"physicsDt: {}, scaledDt: {}, rawRatio: {}, ratio: {}, inputSamplesPerTick: {}, "
					"accurateYDisp: {}, accurateVel: {}",
					playerNumber, m_preVel, postVel, m_preDisp, postDisp, teleported, m_physicsDt, m_scaledDt, rawRatio,
					ratio, inputSamplesPerTick, m_accurateYDisp, m_accurateVel);
			}
		}

		void computeAdjustments() {
			if (m_predictionIncomplete) {
				// Keep instant timing, but invalidate predicted slope history because the
				// uncollided best-effort trajectory is not a reliable slope state source.
				m_playerFields->m_predSlopeValid = false;

				if (config::debugModeEnabled) {
					int playerNumber = m_player->isPlayer1() ? 1 : 2;
					log::debug(
						"collision prediction degraded p{}; keeping best-effort subtick timing", playerNumber);
				}
			}

			double vanillaYDisp = physics::getYDisplacement(m_player, m_scaledDt, m_physicsDt);
			double remainingFraction = 1.0 - m_lastRatio;
			double predictedRemainderYDisp = vanillaYDisp;
			if (m_ridingPredictedMovingGround && m_predictedMovingGroundDelta) {
				predictedRemainderYDisp = m_predictedMovingGroundDelta->y;
			} else if (m_modeOverride && !m_predictedDashActive) {
				auto* predictedMode = &*m_modeOverride;
				predictedRemainderYDisp = physics::advanceYVelocity(m_player, m_accurateVel, m_scaledDt, true,
					m_upsideDownOverride, predictedMode) * m_scaledDt;
			} else if (m_predictedDashActive) {
				predictedRemainderYDisp = m_isPlatformer ?
					m_predictedDashY * m_scaledDt : m_predictedDashY * physics::getXDisplacement(m_player, m_physicsDt);
			}
			m_accurateYDisp += remainingFraction * predictedRemainderYDisp;
			m_playerFields->m_yDispAdjustment = m_accurateYDisp - vanillaYDisp;

			double vanillaYVel = physics::advanceYVelocity(m_player, m_player->m_yVelocity, m_scaledDt, false);
			if (m_predictedDashActive) {
				m_accurateVel = m_isPlatformer ? m_predictedDashY : 0.0;
			} else {
				m_accurateVel = physics::advanceYVelocity(
				m_player, m_accurateVel, m_scaledDt * remainingFraction, true, m_upsideDownOverride,
				m_modeOverride ? &*m_modeOverride : nullptr);
			}
			double& yVelAdjustment = m_playerFields->m_yVelAdjustment;
			yVelAdjustment = (m_predictedDashActive && m_isPlatformer) ?
				m_accurateVel - vanillaYVel : physics::roundVelocity(m_accurateVel) - vanillaYVel;
			m_playerFields->m_predictedYVel = vanillaYVel;
			if (m_isPlatformer) {
				double vanillaXVel =
					physics::advancePlatformerXVelocity(m_player, m_player->m_platformerXVelocity, m_scaledDt);
				double vanillaXDisp = vanillaXVel * m_physicsDt;
				// Use the predicted post-input X velocity: a wall collision may have zeroed it
				// even though the live tick-start value has not changed yet.
				double remainingScaledDt = static_cast<float>(m_scaledDt * (1.0 - m_lastRatio));
				if (m_predictedDashActive) {
					m_accurateXVel = m_predictedDashX;
					m_accurateXDisp += remainingFraction * m_predictedDashX * m_scaledDt;
				} else {
					m_accurateXVel =
						physics::advancePlatformerXVelocity(m_player, m_platformerX, remainingScaledDt,
							m_modeOverride ? &*m_modeOverride : nullptr);
					m_accurateXDisp += remainingFraction * m_physicsDt * m_accurateXVel;
				}
				m_playerFields->m_xDispAdjustment = m_accurateXDisp - vanillaXDisp;

				m_playerFields->m_xVelAdjustment = m_accurateXVel - vanillaXVel;
				m_playerFields->m_predictedXVel = vanillaXVel;
			}
			if (m_slopePrediction && m_slopePrediction->slopeContact) {
				const auto& slope = *m_slopePrediction;
				m_playerFields->m_predSlopeValid = true;
				m_playerFields->m_predSlopeID = slope.slopeID;
				m_playerFields->m_predSlopeAngle = slope.slopeAngle;
				m_playerFields->m_predSlopeFloorTop = slope.slopeFloorTop;
				m_playerFields->m_predSlopeUphill = slope.slopeUphill;
				m_playerFields->m_predSlopeWasOn = slope.slopeWasOn;
				m_playerFields->m_predSlopeOn = slope.slopeOn;
				m_playerFields->m_predSlopeVelocity = slope.slopeVelocity.value_or(0.0);
				m_playerFields->m_predLastSlopeYVelocity = slope.slopeLastYVelocity;
				m_playerFields->m_predGroundYVelocity = slope.slopeGroundYVelocity;
				m_playerFields->m_predSlopeTickDelta = slope.slopeTickDelta;
				if (slope.hasSlopeRotation) {
					m_playerFields->m_predSlopeRotation = slope.slopeRotationTarget;
				}
			} else {
				m_playerFields->m_predSlopeValid = false;
			}

			bool logDebug = config::debugModeEnabled && yVelAdjustment != 0.0;
			if (logDebug) {
				log::debug("predicted vanilla velocity: {}", vanillaYVel);
				log::debug("accurate velocity: {}", physics::roundVelocity(m_accurateVel));
				log::debug("m_yVelAdjustment: {}", yVelAdjustment);
			}
		}
	};
} // namespace

static void processInputs(float dt, bool processEntireQueue) {
	auto* playLayer = PlayLayer::get();
	if (!playLayer) return;

	auto& inputQueue = playLayer->m_queuedButtons;

	auto tickInfo = FrameTiming::getTickInfo(playLayer, dt);
	double inputSamplesPerTick = config::inputHz * tickInfo.m_realDt; // realDt since input hz is realtime

	bool isDual = playLayer->m_gameState.m_isDualMode;

	auto* p1 = playLayer->m_player1;
	auto* p2 = playLayer->m_player2;
	if (p1 && !p1->isVanillaPlayer()) {
		p1 = nullptr;
	}
	if (p2 && (!isDual || !p2->isVanillaPlayer())) {
		p2 = nullptr;
	}

	PlayerTickState playerStates[2] = {
		PlayerTickState(p1, tickInfo),
		PlayerTickState(p2, tickInfo),
	};

	size_t processedCount = 0;

	for (const auto& input : inputQueue) {
		double rawRatio = tickInfo.getRatioFromTimestamp(input.m_timestamp);

		// past the end of this tick, so it belongs to a later one
		if (!processEntireQueue && rawRatio >= 1.0) break;

		processedCount++;

		double ratio = quantizeRatio(std::clamp(rawRatio, 0.0, 1.0), inputSamplesPerTick);
		if (ratio > 0.0) s_usedSubtickInputs = true;
		collisions::setDiagnosticInputIsPress(input.m_isPush);

		for (auto& state : playerStates) {
			if (state.m_player) {
				state.advanceToInput(ratio, input.m_isPush && input.m_button == PlayerButton::Jump);
				state.m_playerFields->m_updateJumpCalled = false;
			}
		}

		playLayer->handleButton(input.m_isPush, static_cast<int>(input.m_button), !input.m_isPlayer2);

		for (auto& state : playerStates) {
			if (state.m_player) state.applyInputResult(ratio, rawRatio, inputSamplesPerTick);
		}

	}

	for (auto& state : playerStates) {
		if (state.m_player) state.computeAdjustments();
	}

	inputQueue.erase(inputQueue.begin(), inputQueue.begin() + processedCount);
}

namespace subtickinputs::api {

	Result<std::vector<PlayerButtonCommandWithRatio>> getInputQueueWithRatios(float dt) {
		auto* playLayer = PlayLayer::get();
		if (!playLayer) return Err("playlayer is null");

		auto tickInfo = FrameTiming::getTickInfo(playLayer, dt);
		double inputSamplesPerTick = config::inputHz * tickInfo.m_realDt;

		std::vector<PlayerButtonCommandWithRatio> result;

		for (const auto& input : playLayer->m_queuedButtons) {
			double ratio = tickInfo.getRatioFromTimestamp(input.m_timestamp);

			// only inputs inside this tick get quantized
			bool isInThisTick = ratio >= 0.0 && ratio < 1.0;
			if (isInThisTick) ratio = quantizeRatio(ratio, inputSamplesPerTick);

			result.push_back({.input = input, .ratio = ratio});
		}

		return Ok(std::move(result));
	}

	Result<void> setInputQueueWithRatios(std::vector<PlayerButtonCommandWithRatio> inputQueue, float dt) {
		auto* playLayer = PlayLayer::get();
		if (!playLayer) return Err("playlayer is null");

		auto tickInfo = FrameTiming::getTickInfo(playLayer, dt);

		// no way this works 😂
		playLayer->m_queuedButtons.clear();
		for (auto& inputWithRatio : inputQueue) {
			auto& inputWithoutRatio = inputWithRatio.input;
			inputWithoutRatio.m_timestamp = tickInfo.getTimestampFromRatio(inputWithRatio.ratio);
			playLayer->m_queuedButtons.push_back(inputWithoutRatio);
		}

		return Ok();
	}

} // namespace subtickinputs::api

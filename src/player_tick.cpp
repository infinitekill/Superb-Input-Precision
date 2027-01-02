#include <cmath>

#include "Prelude.hpp"
#include "SIPlayerObject.hpp"
#include "Config.hpp"

using namespace subtickinputs;

void SIPlayerObject::update(float dt) {
	// [moving-platform probe] log the platform again after move actions and just before
	// the player update, so the pre-input and post-move positions can be compared
	if (config::debugModeEnabled && !useVanilla() && m_lastGroundObject) {
		CCPoint groundPos = m_lastGroundObject->getPosition();
		CCPoint realPos = m_lastGroundObject->getRealPosition();
		const CCPoint& lastPos = m_lastGroundObject->getLastPosition();

		if (realPos.x != lastPos.x || realPos.y != lastPos.y) {
			int playerNumber = isPlayer1() ? 1 : 2;
			log::debug(
				"moving ground before player update p{}: t={}, dt={}, playerPos=({}, {}), yVel={}, "
				"groundYVel={}, onGround={}, touchingGround={}, groundPos=({}, {}), realPos=({}, {}), "
				"lastPos=({}, {})",
				playerNumber, m_totalTime, dt, getPositionX(), getPositionY(), m_yVelocity, m_groundYVelocity,
				m_isOnGround, m_touchingGround, groundPos.x, groundPos.y, realPos.x, realPos.y, lastPos.x,
				lastPos.y);
		}
	}

	if (useVanilla()) {
		PlayerObject::update(dt);
	} else {
		updateWithAdjustments(dt);
	}

	m_fields->m_yDispAdjustment = 0.0; // updateWithAdjustments never clears this when dead or locked
	m_fields->m_xDispAdjustment = 0.0;
	m_fields->m_touchedBlock = nullptr;
}

// How far the touched block's movement had carried the player by the moment of an input.
double SIPlayerObject::getTouchedBlockAdjustment(float dt) {
	GameObject* block = m_fields->m_touchedBlock;
	if (!block) return 0.0;

	CCRect blockRect = block->getObjectRect();
	CCRect lastBlockRect = m_fields->m_touchedBlockRect;
	double pushedYAtInput = m_fields->m_touchedBlockPushedYAtInput;
	double inputRatio = m_fields->m_touchedBlockInputRatio;

	bool isBlockBelow = pushedYAtInput > 0.0;
	double blockEdgeY = isBlockBelow ? blockRect.getMaxY() : blockRect.getMinY();
	double lastBlockEdgeY = isBlockBelow ? lastBlockRect.getMaxY() : lastBlockRect.getMinY();

	double blockMovedY = (blockEdgeY - lastBlockEdgeY) * inputRatio;

	bool blockMovedIntoPlayer = blockMovedY * pushedYAtInput >= 0.0;
	if (blockMovedIntoPlayer) return blockMovedY;

	// How far the player would have moved without being snapped back by the block.
	double playerMovedY = -pushedYAtInput;

	// Gap between player and block if the player only moved by themselves.
	double distanceToBlock = std::abs(blockMovedY) - std::abs(playerMovedY);
	bool keepsUpWithBlock = distanceToBlock <= 0.0;

	// postCollision puts the player back on a block that moved away slowly enough.
	double maxStickDistance = (block->m_isExtraSticky ? 20.0 : 5.0) * dt * inputRatio;
	bool canStickToBlock = !m_fields->m_touchedBlockIsOnHeadSide && !block->m_isNonStickY;
	bool sticksToBlock = canStickToBlock && distanceToBlock < maxStickDistance;

	if (keepsUpWithBlock || sticksToBlock) return blockMovedY;

	// The block moved away too fast and left the player behind.
	return playerMovedY;
}

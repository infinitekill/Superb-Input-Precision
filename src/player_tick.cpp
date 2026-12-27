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
}

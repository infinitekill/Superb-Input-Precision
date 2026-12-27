#pragma once

#include <Geode/modify/PlayerObject.hpp>

#include "Prelude.hpp"

class $modify(SIPlayerObject, PlayerObject) {
	struct Fields {
		bool m_updateJumpCalled = false;

		double m_yDispAdjustment = 0.0;
		double m_yVelAdjustment = 0.0;
		double m_predictedYVel = 0.0; // what m_yVelocity *should* be when m_yVelAdjustment gets applied

		// while sip processes an input, the subtick velocity goes through the same changes as m_yVelocity
		bool m_trackingYVel = false;
		double m_subtickYVel = 0.0;
		double m_lastSeenYVel = 0.0; // m_yVelocity right after the last change the hooks saw

		// m_vanillaInputPos is where the player was right before the last input this tick
		// this is typically just the tick start pos as position doesn't get updated until PlayerObject::update runs
		// but some inputs can write to the position immediately (e.g. a spider click)
		CCPoint m_vanillaInputPos;

		// m_subtickInputPos is where the player should've been at the moment of that input
		// both of these are the tick start position if there hasn't been an input this tick
		CCPoint m_subtickInputPos;

		// [slope state] last successful predicted contact, consumed by the next predicted slope tick.
		bool m_predSlopeValid = false;
		int m_predSlopeID = 0;
		float m_predSlopeAngle = 0.0f;
		bool m_predSlopeFloorTop = false;
		bool m_predSlopeUphill = false;
		bool m_predSlopeWasOn = false;
		bool m_predSlopeOn = false;
		double m_predSlopeVelocity = 0.0;
		double m_predLastSlopeYVelocity = 0.0;
		double m_predGroundYVelocity = 0.0;
		CCPoint m_predSlopeTickDelta;
		float m_predLastSlopeYPos = 0.0f;
		bool m_predSlopeWasMax = false;
		bool m_predSlopeWasMin = false;
		// [slope rotation] predicted target angle set by the last successful slope contact.
		float m_predSlopeRotation = 0.0f;
	};

	static void onModify(auto& self) {
		(void) self.setHookPriority("PlayerObject::update", Priority::Replace);
	}

	void update(float dt);

	void updateJump(float dt);
	void flipGravity(bool flip, bool noEffects);
	void redirectPlayerForce(float rotation, float modifier, float minimum, float maximum);
	void setYVelocity(double velocity, int type);

	void updateWithAdjustments(float dt);
	void beginTrackingYVel(double subtickYVel);
	double endTrackingYVel();
	void applyUnseenYVelOverwrite();
};

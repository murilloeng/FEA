#pragma once

namespace test
{
	namespace revolute3D
	{
		namespace static_nonlinear
		{
			void cardan_joint(void);
			void offset_hanger(void);
			void friction_cycle(void);
			void bennett_linkage(void);
		}
		namespace dynamic_nonlinear
		{
			void friction_brake(void);
			void universal_joint(void);
			void furuta_pendulum(void);
		}
	}
}
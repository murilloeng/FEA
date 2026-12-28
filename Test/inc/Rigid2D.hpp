#pragma once

namespace test
{
	namespace rigid2D
	{
		namespace static_nonlinear
		{
			void spring_bending(void);
			void spring_buckling(void);
		}
		namespace dynamic_linear
		{
			void linear_bar(void);
			void linear_base_motion(void);
		}
		namespace dynamic_nonlinear
		{
			void double_pendulum(void);
			void single_pendulum(void);
		}
	}
}
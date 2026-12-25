#pragma once

//std
#include <cstdint>

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			enum class Force : uint32_t
			{
				Axial, Shear_2, Shear_3, Torsion, Bending_2, Bending_3, Last
			};
		}
	}
}
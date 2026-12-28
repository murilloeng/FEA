#pragma once

//Math
#include "Math/inc/Linear/Matrix.hpp"

//FEA
#include "FEA/inc/Mesh/Joints/Joint.hpp"

namespace fea
{
	namespace mesh
	{
		namespace joints
		{
			class Revolute3D : public Joint
			{
			public:
				//constructors
				Revolute3D(void);

				//destructor
				~Revolute3D(void);

				//data
				math::Vec3& axis(void);
				const math::Vec3& axis(void) const;

			protected:
				//analysis
				void check(void) override;
				void create_constraints(void) const override;
				void create_dependencies(void) const override;

				//draw
				void draw_setup(draw::Data&) const override;
				void draw_update(draw::Data&) const override;

				//data
				math::Vec3 m_axis;
			};
		}
	}
}
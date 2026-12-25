#pragma once

//Math
#include "Math/inc/Linear/Matrix.hpp"
#include "Math/inc/Quadrature/Quadrature.hpp"

//FEA
#include "FEA/inc/Mesh/Points/Section.hpp"
#include "FEA/inc/Mesh/Shapes/1D/Line.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Frame.hpp"

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			class Beam : public Frame
			{
			public:
				//constructor
				Beam(void);

				//destructor
				~Beam(void);

				//data
				static bool shear(bool);
				static bool shear(void);

				math::quadrature::Quadrature& quadrature(void);

			protected:
				//analysis
				void check(void) override;
				void setup(void) override;
				void update(void) override;
				void restore(void) override;

				//data
				static bool m_shear;

				shapes::Line* m_shape;
				std::vector<points::Section> m_points;
				math::quadrature::Quadrature m_quadrature;
			};
		}
	}
}
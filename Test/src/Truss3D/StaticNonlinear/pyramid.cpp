//std
#include <cmath>

//Test
#include "FEA/Test/inc/Truss3D.hpp"

//Sections
#include "Sections/inc/CHS.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Truss3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/StaticNonlinear.hpp"

//data
static const uint32_t n = 3;
static const double H = 1.00e-01;
static const double R = 1.00e+00;
static const double E = 2.10e+11;
static const double L = sqrt(H * H + R * R);

static double function(double u)
{
	return -(1 + u / H) * (2 + u / H) * u / H;
}

void test::truss3D::static_nonlinear::pyramid(void)
{
	//data
	fea::Model model;
	sections::CHS section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//nodes
	model.mesh()->create_node(0, 0, H);
	for(uint32_t i = 0; i < n; i++)
	{
		const double t = 2 * M_PI / n * i;
		model.mesh()->create_node(R * cos(t), R * sin(t), 0);
	}
	//elements
	section.compute();
	material.elastic_modulus(E);
	for(uint32_t i = 0; i < n; i++)
	{
		model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {i + 1, 0});
		((fea::mesh::elements::Truss3D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Truss3D*) model.mesh()->element(i))->material(&material);
	}
	fea::mesh::elements::Truss::strain_measure(fea::mesh::elements::StrainMeasure::Quadratic);
	//supports
	for(uint32_t i = 0; i < n; i++)
	{
		model.boundary()->create_support(i + 1, fea::mesh::nodes::DOF::Translation_1);
		model.boundary()->create_support(i + 1, fea::mesh::nodes::DOF::Translation_2);
		model.boundary()->create_support(i + 1, fea::mesh::nodes::DOF::Translation_3);
	}
	//loads
	const double A = section.area();
	const double P = n * E * A / 2 * pow(H / L, 3);
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(0, fea::mesh::nodes::DOF::Translation_3, -P);
	//setup
	model.analysis()->solver_static_nonlinear()->enable();
	model.analysis()->solver_static_nonlinear()->silent(true);
	model.analysis()->solver_static_nonlinear()->step_max(400);
	model.analysis()->solver_static_nonlinear()->stability(true);
	model.analysis()->solver_static_nonlinear()->load_combination(0);
	model.analysis()->solver_static_nonlinear()->watch_dof().node(0);
	model.analysis()->solver_static_nonlinear()->eigen_std().vectors(3);
	model.analysis()->solver_static_nonlinear()->watch_dof().dof(fea::mesh::nodes::DOF::Translation_3);
	model.analysis()->solver_static_nonlinear()->continuation().type(math::solvers::Continuation::Type::ArcLengthCylindrical);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Truss 3D/Static Nonlinear/Pyramid");
	model.analysis()->solver()->save("Test/data/Truss 3D/Static Nonlinear/Pyramid/data.txt");
	model.analysis()->solver_static_nonlinear()->save("Test/data/Truss 3D/Static Nonlinear/Pyramid/data.txt", {{0, fea::mesh::nodes::DOF::Translation_3}});
	//validator
	validator.create_item();
	validator.item(0)->function(function);
	validator.item(0)->load_numeric("Test/data/Truss 3D/Static Nonlinear/Pyramid/data.txt", 0, 1);
	//validation
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Truss 3D/Static Nonlinear/Pyramid/plot.gp");
}
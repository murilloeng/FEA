//std
#include <cmath>

//Test
#include "FEA/Test/inc/Revolute3D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Linear/Matrix.hpp"
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Joints/Type.hpp"
#include "FEA/inc/Mesh/Joints/Revolute3D.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/StaticNonlinear.hpp"

/*
	Bar hanging from the tip of a horizontal shaft, by a hinge at a distance from the axis of the shaft. The two nodes of the
	joint are at different positions. A vertical force at the end of the bar twists the shaft by the moment of the force
	about its axis, which includes the offset of the hinge. The bending of the shaft and of the bar is negligible.
*/

//data
static const uint32_t ne = 10;
static const double L = 1.00e+00;
static const double b = 2.50e-01;
static const double d = 5.00e-01;
static const double GJ = 1.00e+00;
static const double EI = 1.00e+05;

static double force(double q)
{
	return GJ / L * q / (d * cos(q) - b * sin(q));
}

void test::revolute3D::static_nonlinear::offset_hanger(void)
{
	//data
	fea::Model model;
	sections::Generic section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	//nodes: shaft and bar
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(i * L / ne, 0, 0);
	}
	model.mesh()->create_node(L, d, +0);
	model.mesh()->create_node(L, d, -b);
	//joints
	model.mesh()->create_joint(joint::Revolute3D, {ne, ne + 1});
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(0))->axis() = math::Vec3(0, 1, 0);
	//elements
	section.area(1);
	section.inertia(0, 1);
	section.inertia(1, 1);
	material.elastic_modulus(EI);
	section.torsion_constant(2 * GJ / EI);
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_element(element::Beam3D, {i < ne ? i : ne + 1, i < ne ? i + 1 : ne + 2});
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->material(&material);
	}
	((fea::mesh::elements::Beam3D*) model.mesh()->element(ne))->major_axis() = math::Vec3(0, 1, 0);
	//supports: clamp and guide of the bar
	model.boundary()->create_support(0, dof::Rotation_1);
	model.boundary()->create_support(0, dof::Rotation_2);
	model.boundary()->create_support(0, dof::Rotation_3);
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	model.boundary()->create_support(ne + 2, dof::Translation_1);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(ne + 2, dof::Translation_3, -1);
	//setup
	model.analysis()->solver_static_nonlinear()->enable();
	model.analysis()->solver_static_nonlinear()->silent(true);
	model.analysis()->solver_static_nonlinear()->step_max(100);
	model.analysis()->solver_static_nonlinear()->step_size(5.00e-02);
	model.analysis()->solver_static_nonlinear()->load_combination(0);
	model.analysis()->solver_static_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_static_nonlinear()->watch_dof().dof(dof::Rotation_1);
	model.analysis()->solver_static_nonlinear()->stop_criteria().load_max(4.00e+00);
	model.analysis()->solver_static_nonlinear()->convergence().type_add(math::solvers::Convergence::Type::State);
	model.analysis()->solver_static_nonlinear()->stop_criteria().add_type(math::solvers::StopCriteria::Type::LoadLimitMaximum);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Revolute 3D/Static Nonlinear/Offset Hanger");
	model.analysis()->solver_static_nonlinear()->save("Test/data/Revolute 3D/Static Nonlinear/Offset Hanger/data.txt", {
		{ne, dof::Rotation_1}, {ne + 2, dof::Translation_2}, {ne + 2, dof::Translation_3}
	});
	//validator: force and position of the end of the bar
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->load_numeric("Test/data/Revolute 3D/Static Nonlinear/Offset Hanger/data.txt", 0, i + 1);
	}
	validator.item(2)->function([](double q){ return force(-q); });
	validator.item(0)->function([](double q){ return d * (cos(q) - 1) + b * sin(q); });
	validator.item(1)->function([](double q){ return d * sin(q) - b * (cos(q) - 1); });
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Revolute 3D/Static Nonlinear/Offset Hanger/plot.gp");
}
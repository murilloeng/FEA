//std
#include <cmath>

//Test
#include "FEA/Test/inc/Beam3D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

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
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/Node.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	Clamped circular arch of 215 degrees, with a vertical and an out of plane forces at its apex, which grow until t = 1 and
	then stay constant. The arch falls sideways and swings back. The results are the displacements at one third of it.
	Data and published curves: Le, Battini and Hjiaj, "Dynamics of 3D beam elements in a corotational context: a
	comparative study of established and new formulations", Finite Elem. Anal. Des. 61, 97-111, 2012, section 9.1.6. The
	curves were extracted from the vector figure 13.
	The rotational inertia of the paper is not the one of a section with these stiffnesses. The difference is given by a
	second layer of elements with rotational inertia and almost no stiffness or mass.
*/

//data
static const uint32_t ne = 12;
static const uint32_t ns = 300;
static const double F = 1.00e+01;
static const double R = 1.00e+01;
static const double T = 3.00e+01;
static const double J = 1.00e+01;
static const double EA = 1.00e+04;
static const double EI = 5.00e+02;

void test::beam3D::dynamic_nonlinear::deep_arch(void)
{
	//data
	fea::Model model;
	sections::Generic beam, layer;
	math::validation::Validator validator;
	materials::Uniaxial beam_material, layer_material;
	//nodes
	for(uint32_t i = 0; i <= ne; i++)
	{
		const double t = M_PI / 2 + 215 * M_PI / 180 * (0.50 - double(i) / ne);
		model.mesh()->create_node(R * cos(t), R * sin(t), 0);
	}
	//sections
	beam.area(1);
	beam.shear_area(0, 2);
	beam.shear_area(1, 2);
	beam.inertia(0, EI / EA);
	beam.inertia(1, EI / EA);
	beam.torsion_constant(EI / EA * 2);
	layer.inertia(0, 1);
	layer.inertia(1, 1);
	layer.area(1.00e-09);
	layer.shear_area(0, 1.00e-09);
	layer.shear_area(1, 1.00e-09);
	beam_material.specific_mass(1);
	beam_material.elastic_modulus(EA);
	layer_material.elastic_modulus(1.00e-06);
	layer_material.specific_mass(J - EI / EA);
	//elements
	for(uint32_t i = 0; i < 2 * ne; i++)
	{
		const uint32_t j = i % ne;
		model.mesh()->create_element(fea::mesh::elements::Type::Beam3D, {j, j + 1});
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->section(i < ne ? &beam : &layer);
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->material(i < ne ? &beam_material : &layer_material);
	}
	fea::mesh::elements::Beam::shear(true);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	model.boundary()->create_support(0, dof::Rotation_1);
	model.boundary()->create_support(0, dof::Rotation_2);
	model.boundary()->create_support(0, dof::Rotation_3);
	model.boundary()->create_support(ne, dof::Translation_1);
	model.boundary()->create_support(ne, dof::Translation_2);
	model.boundary()->create_support(ne, dof::Translation_3);
	model.boundary()->create_support(ne, dof::Rotation_1);
	model.boundary()->create_support(ne, dof::Rotation_2);
	model.boundary()->create_support(ne, dof::Rotation_3);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(ne / 2, dof::Translation_2, -F);
	model.boundary()->load_case(0)->create_load_node(ne / 2, dof::Translation_3, +F);
	model.boundary()->load_case(0)->load_node(0)->time_function([](double t){ return fmin(t, 1); });
	model.boundary()->load_case(0)->load_node(1)->time_function([](double t){ return fmin(t, 1); });
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne / 3);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_3);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-05);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	fea::mesh::elements::Beam::shear(false);
	//save
	model.save_results("Test/data/Beam 3D/Dynamic Nonlinear/Deep Arch");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Beam 3D/Dynamic Nonlinear/Deep Arch/data.txt", {
		{ne / 3, dof::Translation_1}, {ne / 3, dof::Translation_2}, {ne / 3, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(5.00e-03);
		validator.item(i)->load_numeric("Test/data/Beam 3D/Dynamic Nonlinear/Deep Arch/data.txt", 9, 3 * i);
		validator.item(i)->load_reference("Test/data/Beam 3D/Dynamic Nonlinear/Deep Arch/published.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 3D/Dynamic Nonlinear/Deep Arch/plot.gp");
}
# ArduPilot Documentation Contributing Guide

Welcome to the ArduPilot documentation contributing guide. This document serves as the central hub for all documentation standards, templates, and workflows that support our comprehensive documentation initiative.

## Overview

ArduPilot is transforming from inconsistent inline documentation into a comprehensively documented codebase that serves over 1 million active installations worldwide. This initiative aims to create complete Doxygen-style API documentation, detailed inline comments, module-level guides, and architectural documentation throughout the entire codebase.

### Documentation Objectives

- **Complete API Documentation**: 100% coverage of all public methods and interfaces using Doxygen standards
- **Safety-Critical Code Documentation**: Enhanced documentation for all failsafe mechanisms and safety systems
- **Module-Level Guides**: README.md files for all major components explaining architecture and usage
- **Inline Code Comments**: Detailed explanations of complex algorithms and safety-critical code paths
- **Architecture Visualization**: Mermaid diagrams showing system relationships and data flow
- **Parameter Documentation**: Enhanced @Param descriptions with context and safety implications

## Quick Start for Contributors

### 1. Before You Begin

- Read the [ArduPilot Code of Conduct](../../CODE_OF_CONDUCT.md)
- Review the main [ArduPilot README](../../README.md) for project context
- Familiarize yourself with the [ArduPilot Developer Wiki](https://ardupilot.org/dev/)

### 2. Documentation Standards Overview

All ArduPilot documentation follows these core principles:

- **Safety First**: Safety-critical code requires comprehensive warnings and failure mode documentation
- **Precision and Accuracy**: Every technical detail must be verified against current implementation
- **Consistency**: Use standardized templates and naming conventions throughout
- **Completeness**: No public API should remain undocumented
- **Maintainability**: Documentation must be easy to update as code evolves

### 3. Quick Implementation Checklist

When adding or modifying code, ensure you:

- [ ] Add complete Doxygen comments for all public methods
- [ ] Include @warning tags for safety-critical parameters and behavior
- [ ] Update or create module README.md if architectural changes occur
- [ ] Add inline comments explaining complex logic or safety mechanisms
- [ ] Document all parameters with @Param tags including units and ranges
- [ ] Include source citations when referencing algorithms or standards

## Documentation Standards and Guidelines

### Core Documentation Standards

| Document | Purpose | When to Use |
|----------|---------|-------------|
| [Documentation Style Guide](documentation_style_guide.md) | Comprehensive style standards for all documentation types | Required for all documentation contributions |
| [Safety-Critical Guidelines](safety_critical_guidelines.md) | Special requirements for documenting safety systems | Required for failsafe, flight control, and navigation code |
| [Inline Comment Guidelines](inline_comment_guidelines.md) | Standards for code-level documentation | Required for complex algorithms and safety-critical sections |

### Documentation Templates

| Template | File Type | Usage |
|----------|-----------|-------|
| [Doxygen Template](doxygen_template.h) | .h header | Template for all public API documentation |
| [Module README Template](module_readme_template.md) | README.md | Template for library and vehicle module documentation |
| [Parameter Documentation Guide](parameter_documentation_guide.md) | @Param tags | Enhanced parameter documentation standards |

### Specialized Documentation Standards

| Document | Scope | Requirements |
|----------|-------|--------------|
| [Mermaid Diagram Standards](mermaid_diagram_standards.md) | System architecture visualization | Required for complex system relationships and workflows |

## Documentation Workflow

### Development Integration Process

#### 1. Code Development Phase
- Write code with documentation-first mindset
- Add comprehensive Doxygen comments as you develop
- Include inline comments for complex logic
- Document parameters with enhanced @Param descriptions

#### 2. Documentation Review Phase
- Self-review against documentation style guide
- Ensure all safety-critical code has appropriate warnings
- Verify technical accuracy of all documented claims
- Check completeness of public API documentation

#### 3. Pull Request Submission
- Include documentation changes in the same PR as code changes
- Reference specific documentation standards used
- Highlight any safety-critical documentation additions
- Provide context for architectural documentation changes

#### 4. Code Review Integration
- Documentation review is part of standard code review process
- Reviewers must validate technical accuracy of documentation
- Safety-critical documentation requires additional review scrutiny
- Incomplete documentation blocks PR acceptance

### Documentation-Only Contributions

#### Types of Documentation Contributions
- Module README.md creation for undocumented libraries
- API documentation completion for existing code
- Safety system documentation enhancement
- Architecture diagram creation and updates
- Parameter description improvements

#### Submission Process
1. **Issue Creation**: Document the documentation gap or improvement needed
2. **Research Phase**: Analyze existing code to understand functionality
3. **Draft Creation**: Use appropriate templates for consistency
4. **Technical Validation**: Verify all technical claims against source code
5. **Review Submission**: Submit PR with comprehensive documentation changes

## Documentation Quality Assurance

### Review Standards

#### Technical Accuracy Requirements
- All documented behavior must match actual code implementation
- Parameter ranges and defaults must be verified against source
- Safety implications must be accurate and complete
- Algorithm descriptions must reflect current implementation

#### Completeness Verification
- No public method should lack Doxygen documentation
- All parameters must have descriptions including units and safety ranges
- Safety-critical paths must have comprehensive inline documentation
- Module architecture must be explained in README.md files

#### Consistency Checks
- Documentation style matches project standards
- Terminology usage is consistent across modules
- Template formats are properly followed
- Cross-references between documents are accurate

### Documentation Testing

#### Automated Validation
- Doxygen builds must complete without warnings
- Parameter documentation integrity is automatically verified
- Cross-reference link validation ensures documentation coherence
- Code coverage tools track documentation completeness

#### Manual Review Process
- Technical reviewers validate implementation accuracy
- Safety experts review all safety-critical documentation
- Architecture reviewers ensure system-level documentation coherence
- User experience validation for module-level guides

## Maintenance and Updates

### Documentation Lifecycle Management

#### Regular Maintenance Tasks
- **Quarterly Review**: Major documentation accuracy verification
- **Release Updates**: Documentation updates for new features and changes
- **Template Evolution**: Style guide and template improvements based on usage
- **Consistency Audits**: Cross-module documentation consistency verification

#### Continuous Improvement Process
- **Community Feedback**: Incorporate user suggestions for documentation improvements
- **Standards Evolution**: Update standards based on best practices and tool improvements
- **Tool Integration**: Enhance automation for documentation generation and validation
- **Training Materials**: Develop contributor education resources

### Documentation Issue Management

#### Issue Classification
- **Critical**: Safety-critical documentation errors requiring immediate attention
- **High**: Public API documentation gaps affecting user experience
- **Medium**: Module documentation improvements and consistency issues
- **Low**: Style consistency and enhancement suggestions

#### Resolution Process
1. **Issue Triage**: Classify documentation issues by severity and scope
2. **Assignment**: Match issues to contributors with appropriate expertise
3. **Implementation**: Follow standard documentation workflow for resolution
4. **Validation**: Verify fixes meet quality standards before closure

## Communication and Support

### Documentation Community

#### Communication Channels
- **Primary Discussion**: [ArduPilot Developer Forum](https://discuss.ardupilot.org/)
- **Real-time Chat**: [ArduPilot Discord #documentation](https://discord.com/channels/ardupilot)
- **GitHub Issues**: [Documentation Issues](https://github.com/ArduPilot/ardupilot/issues)

#### Getting Help
- **Style Questions**: Reference the Documentation Style Guide or ask in Discord
- **Technical Accuracy**: Consult with subsystem maintainers listed in main README
- **Template Usage**: Review template files and examples in this directory
- **Review Process**: Contact documentation reviewers through GitHub PR comments

### Expert Reviewers

#### Documentation Review Team
- **Safety Systems**: Consult maintainers for attitude control, navigation, and failsafe systems
- **Architecture Documentation**: Engage with core developers for system-level documentation
- **API Documentation**: Work with library maintainers for technical accuracy
- **User Experience**: Collaborate with wiki editors and support forum contributors

#### Review Assignment Process
- **Automatic Assignment**: GitHub automatically assigns reviewers based on changed files
- **Manual Assignment**: Request specific expertise for complex documentation changes
- **Community Review**: Encourage community feedback on public-facing documentation
- **Final Approval**: Core maintainers provide final approval for significant documentation changes

## Documentation Standards Compliance

### Mandatory Requirements

#### All Code Contributions Must Include
- [ ] Complete Doxygen documentation for all public methods
- [ ] Enhanced @Param documentation for all parameters
- [ ] Inline comments for complex algorithms and safety-critical code
- [ ] Updated module README.md if architectural changes occur
- [ ] Appropriate @warning and @note tags for safety implications

#### Documentation-Only Contributions Must Include
- [ ] Technical accuracy verification against source code
- [ ] Compliance with documentation style guide
- [ ] Use of appropriate templates and formats
- [ ] Cross-reference validation and link verification
- [ ] Safety-critical documentation review when applicable

### Quality Gates

#### Pre-Submission Checklist
- [ ] All documentation follows style guide standards
- [ ] Technical claims are verified against current implementation
- [ ] Safety-critical documentation includes appropriate warnings
- [ ] Cross-references and links are validated
- [ ] Template formats are correctly applied

#### Review Requirements
- [ ] Documentation reviewer approval required
- [ ] Technical accuracy validated by subject matter expert
- [ ] Safety-critical documentation receives additional scrutiny
- [ ] Consistency with existing documentation verified
- [ ] Completeness assessed against documentation standards

## Resources and References

### ArduPilot Project Resources
- [Main Project Repository](https://github.com/ArduPilot/ardupilot)
- [Developer Documentation Wiki](https://ardupilot.org/dev/)
- [Contributing Guidelines](https://ardupilot.org/dev/docs/contributing.html)
- [Release Procedures](https://ardupilot.org/dev/docs/release-procedures.html)

### External Documentation Standards
- [Doxygen Documentation](https://www.doxygen.nl/manual/)
- [Mermaid Diagram Syntax](https://mermaid.js.org/)
- [GitHub Markdown Guide](https://guides.github.com/features/mastering-markdown/)
- [Technical Writing Best Practices](https://developers.google.com/tech-writing)

### Development Tools
- [Mission Planner](https://ardupilot.org/planner/) - Ground control station for testing
- [MAVProxy](https://ardupilot.org/mavproxy/) - Command line ground station
- [SITL Simulator](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html) - Software-in-the-loop testing

## Contributing to This Guide

This documentation guide is a living document that evolves with the ArduPilot project. We welcome contributions to improve documentation standards, templates, and processes.

### Improvement Suggestions
- **Standards Enhancement**: Propose improvements to documentation standards and style guides
- **Template Evolution**: Suggest template modifications based on usage experience
- **Process Optimization**: Recommend workflow improvements to increase efficiency
- **Tool Integration**: Propose automation enhancements for documentation generation

### Submission Process
1. **Discussion**: Start with discussion in Discord #documentation or developer forum
2. **Issue Creation**: Create GitHub issue describing proposed improvement
3. **Implementation**: Submit PR with proposed changes following standard review process
4. **Community Review**: Allow community feedback and iteration
5. **Integration**: Merge approved changes and update contributor guidance

## Conclusion

Comprehensive documentation is essential for ArduPilot's continued success as the world's most advanced open-source autopilot system. By following these standards and contributing to our documentation initiative, you help ensure that ArduPilot remains accessible, safe, and maintainable for our growing community of over 1 million active installations worldwide.

Thank you for contributing to ArduPilot's documentation excellence!

---

**Last Updated**: Created as part of comprehensive documentation initiative  
**Maintained By**: ArduPilot Documentation Team  
**Contact**: [Discord #documentation](https://discord.com/channels/ardupilot) | [Developer Forum](https://discuss.ardupilot.org/)
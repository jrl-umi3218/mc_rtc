# coding: utf-8
# Generate pages from individual records in yml files
# (c) 2014-2016 Adolfo Villafiorita
# Distributed under the conditions of the MIT License

require 'active_support/core_ext/hash/deep_merge'
require 'cgi'
require 'json'
require_relative 'doxygen.rb'

module Jekyll

  module SchemaReferenceFilters
    def link_json_references(html, references, schema_id)
      return html unless references.respond_to?(:each) && schema_id

      references.each_with_index do |reference, index|
        label = reference["label"]
        next unless label.is_a?(String)

        escaped_label = CGI.escapeHTML(label)
        detail_name = CGI.escapeHTML(reference["title"] || label)
        target = "collapse_#{schema_id}_raw_ref_#{index}"
        link = %(<a class="json-schema-detail-trigger json-raw-ref-link" role="button" data-target="##{target}" data-detail-name="#{detail_name}" aria-expanded="false" aria-controls="#{target}" aria-label="View #{detail_name} raw schema">&quot;#{escaped_label}&quot;</a>)
        html = html.gsub(/(<span class="s[0-9]+">)"#{Regexp.escape(label)}"(<\/span>)/, "\\1#{link}\\2")
      end

      html
    end
  end
  Liquid::Template.register_filter(SchemaReferenceFilters)

  module Sanitizer
    # strip characters and whitespace to create valid filenames, also lowercase
    def sanitize_filename(name)
      if(name.is_a? Integer)
        return name.to_s
      end
      return name.tr(
  "ÀÁÂÃÄÅàáâãäåĀāĂăĄąÇçĆćĈĉĊċČčÐðĎďĐđÈÉÊËèéêëĒēĔĕĖėĘęĚěĜĝĞğĠġĢģĤĥĦħÌÍÎÏìíîïĨĩĪīĬĭĮįİıĴĵĶķĸĹĺĻļĽľĿŀŁłÑñŃńŅņŇňŉŊŋÑñÒÓÔÕÖØòóôõöøŌōŎŏŐőŔŕŖŗŘřŚśŜŝŞşŠšſŢţŤťŦŧÙÚÛÜùúûüŨũŪūŬŭŮůŰűŲųŴŵÝýÿŶŷŸŹźŻżŽž",
  "AAAAAAaaaaaaAaAaAaCcCcCcCcCcDdDdDdEEEEeeeeEeEeEeEeEeGgGgGgGgHhHhIIIIiiiiIiIiIiIiIiJjKkkLlLlLlLlLlNnNnNnNnnNnNnOOOOOOooooooOoOoOoRrRrRrSsSsSsSssTtTtTtUUUUuuuuUuUuUuUuUuUuWwYyyYyYZzZzZz"
).downcase.strip.gsub(' ', '-').gsub(/[^\w.-]/, '')
    end
  end

  class AllSchemasPage < Page
    include Sanitizer

    def display_category(category)
      return @categories.include?(category)
    end

    def initialize(site, base, out, schemas, categories, links = {})
      @site = site
      @base = base
      @dir = '/'
      @name = out
      @categories = categories

      menu = {}
      categories.each do |category|
        menu[category] = {}
        schemas[category].each do |name, schema|
          # one can include the full namespace API
          # in the title to automatically link it with the corresponding doxygen page
          # Strip the namespace for the menu display
          display = schema["title"].split("::").last
          menu[category][name] = {
            "active" => false,
            "display" => display
          }
        end
      end

      self.process(@name)
      self.read_yaml(File.join(base, '_layouts'), "json.html")
      self.data['title'] = 'titles.json'
      self.data['menu'] = menu
      self.data['all_schemas'] = {}
      self.data['links'] = links
      schemas.each { |category, cat_schemas|
        if display_category(category)
          self.data['all_schemas'][category] = {}
          cat_schemas.each { |name, schema|

            self.data['all_schemas'][category][name] = {}
            self.data['all_schemas'][category][name]["schema"] = schema

            example_json = {}
            example_json["lang"] = "json"
            example_json["name"] = "JSON"
            json_path = File.join(base, '_examples', 'json', category, name + '.json')
            begin
              example_json["source"] = File.read(json_path)
            rescue Errno::ENOENT
              msg = "ERROR: JSON example file not found. Please create: #{json_path}"
              example_json["source"] = "//#{msg}"
              puts msg
            end

            example_yaml = {}
            example_yaml["lang"] = "yaml"
            example_yaml["name"] = "YAML"
            yaml_path = File.join(base, '_examples', 'yaml', category, name + '.yaml')
            begin
              example_yaml["source"] = File.read(yaml_path)
            rescue Errno::ENOENT
              msg = "ERROR: YAML example file not found. Please create: #{yaml_path}"
              example_yaml["source"] = "# #{msg}"
              puts msg
            end

            self.data['all_schemas'][category][name]["example"] = [example_json, example_yaml]
          }
        end
      }
    end
  end


  class SchemaPagesGenerator < Generator
    safe true

    def raw_references(site, category, name, source)
      parsed = JSON.parse(source)
      refs = []
      visited_sources = {}
      walk = lambda do |value|
        if value.is_a?(Hash)
          if value["$ref"].is_a?(String)
            parts = (category.split('/') + value["$ref"].split('/')).reject { |part| part == "." }
            normalized = []
            parts.each do |part|
              if part == ".."
                normalized.pop
              else
                normalized << part
              end
            end
            target_category = normalized[-2]
            target_name = normalized[-1]&.sub(/\.json\z/, "")
            if target_category && target_name && target_category != "definitions"
              page = if target_category == "common"
                       nil
                     elsif %w[mc_rtc mc_control mc_rbdyn ConstraintSet MetaTask State Observers].include?(target_category)
                       "json.html"
                     else
                       "json-full.html"
                     end
              target_path = File.join(site.source, '_data', 'schemas', target_category, "#{target_name}.json")
              begin
                target_source = File.read(target_path)
                target_schema = JSON.parse(target_source)
                refs << {
                  "label" => value["$ref"],
                  "title" => target_schema["title"] || target_name,
                  "href" => page && "#{page}##{target_category}/#{target_name}",
                  "source" => target_source,
                  "source_file" => "doc/_data/schemas/#{target_category}/#{target_name}.json",
                  "source_url" => "json/schemas/#{target_category}/#{target_name}.json"
                }
                unless visited_sources[target_path]
                  visited_sources[target_path] = true
                  walk.call(JSON.parse(target_source))
                end
              rescue Errno::ENOENT
                puts "[raw_references] WARNING: Source file does not exist: #{target_path}"
              rescue JSON::ParserError
                puts "[raw_references] WARNING: Invalid JSON source file: #{target_path}"
              end
            end
          end
          value.each_value { |child| walk.call(child) }
        elsif value.is_a?(Array)
          value.each { |child| walk.call(child) }
        end
      end
      walk.call(parsed)
      refs.uniq
    rescue JSON::ParserError
      []
    end

    def resolveAllOf(schema)
      if schema.is_a?(Array)
        schema.each_index{ | index |
          schema[index] = resolveAllOf(schema[index])
        }
        return schema
      end
      if not schema.is_a?(Hash)
        return schema
      end
      if schema.has_key?("allOf")
        source_file = schema["source_file"]
        source_url = schema["source_url"]
        documentation_href = schema["documentation_href"]
        raw_source = schema["raw_source"]
        raw_references = schema["raw_references"]
        schema["allOf"].each_index{ | index |
          resolveAllOf(schema["allOf"][index])
          schema = schema.deep_merge(resolveAllOf(schema["allOf"][index]))
        }
        schema.delete("allOf");
        schema["source_file"] = source_file if source_file
        schema["source_url"] = source_url if source_url
        schema["documentation_href"] = documentation_href if documentation_href
        schema["raw_source"] = raw_source if raw_source
        schema["raw_references"] = raw_references if raw_references
      end
      schema.each{ | key, value |
        schema[key] = resolveAllOf(schema[key])
      }
    end



    # FIXME::
    # - does not resolve oneOf within "array": { "item": { ... } }
    # - resolve additionalProperties
    def resolveRef(site, schema, parent = nil, key_out = nil, root = nil)
      if root == nil
        root = schema
      end
      if not schema.is_a?(Hash)
        if schema.is_a?(Array)
          schema.each_index{ | index |
            resolveRef(site, schema[index], schema, index, root)
          }
        end
        return
      end
      schema.each{ | key, value |
        if key == "$ref"
          category = value.split('/')[-2]
          name = value.split('/')[-1].gsub(".json", "").gsub(".", "")
          # Recursively resolve the referenced schema
          if category != "definitions"
            if site.data["schemas"].key?(category) && site.data["schemas"][category].key?(name)
              resolveRef(site, site.data["schemas"][category][name])
              referenced = site.data["schemas"][category][name].dup()
            else
              puts "[resolveRef] WARNING: Path does not exist: site.data['schemas'][#{category}][#{name}]"
              referenced = {}
            end
          else
            if root.is_a?(Hash) && root.key?(category) && root[category].is_a?(Hash) && root[category].key?(name)
              resolveRef(site, root[category][name], nil, nil, root)
              referenced = root[category][name].dup()
            else
              puts "[resolveRef] WARNING: Path does not exist: root['#{category}']['#{name}']"
              referenced = {}
            end
          end

          # Remove $ref from the referencing object before merging
          referencing = parent[key_out].dup
          referencing.delete("$ref")
          raw_source = referencing["raw_source"]
          raw_references = referencing["raw_references"]
          source_file = referencing["source_file"]
          source_url = referencing["source_url"]
          documentation_href = referencing["documentation_href"]

          # Merge referenced schema and referencing object, referencing takes precedence
          merged = referenced.deep_merge(referencing)
          merged["raw_source"] = raw_source if raw_source
          merged["raw_references"] = raw_references if raw_references
          merged["source_file"] = source_file if source_file
          merged["source_url"] = source_url if source_url
          merged["documentation_href"] = documentation_href if documentation_href
          # Keep the original reference available to the documentation renderer.
          # The resolved schema still provides the parsed details, while the
          # reference value can open the referenced schema's raw source.
          merged["ref"] = value
          merged["ref_target"] = value

          parent[key_out] = merged
        else
          resolveRef(site, value, schema, key, root)
        end
      }
    end



    # Try to resolve Doxygen link based on the schema's title and the doxytag file
    # Fills schema.api:
    # - doxygen id if there a doxygen entry was found in the doxytag file
    # - empty otherwise
    def resolveDoxygen(schema, name)
      doxygenId = get_page(name)
      unless doxygenId.empty?
        schema["api"] = doxygenId
      end
    end

    def generate(site)
      return if ENV['MC_RTC_JEKYLL_SKIP_JSON_SCHEMAS'] == '1'

      site.data["schemas"].each { |category, schemas|
        schemas.each { |name, schema|
          schema["source_file"] = "doc/_data/schemas/#{category}/#{name}.json"
          schema["source_url"] = "json/schemas/#{category}/#{name}.json"
          schema["documentation_href"] = if %w[mc_rtc mc_control mc_rbdyn ConstraintSet MetaTask State Observers].include?(category)
                                          "json.html##{category}/#{name}"
                                        else
                                          "json-full.html##{category}/#{name}"
                                        end
          schema_path = File.join(site.source, '_data', 'schemas', category, "#{name}.json")
          begin
            schema["raw_source"] = File.read(schema_path)
            schema["raw_references"] = raw_references(site, category, name, schema["raw_source"])
          rescue Errno::ENOENT
            schema["raw_source"] = nil
            schema["raw_references"] = []
          end
        }
      }

      site.data["schemas"].each { |category, schemas|
        if category != "common"
          schemas.each { |name, schema|
            resolveRef(site, schema)
            schema = resolveAllOf(schema)
            resolveDoxygen(schema, schema['title'])
            site.data["schemas"][category][name] = schema
          }
        end
      }
      # Write generated schemas to a temporary file (for debug purposes)
      File.open('/tmp/mc-rtc-doc-json-schemas.json', 'w') { |file| file.write(JSON.pretty_generate(site.data["schemas"])) }
      # puts "Generated json schema has been saved to /tmp/mc-rtc-doc-json-schemas.json"
      default_categories = ["mc_rtc", "mc_control", "mc_rbdyn", "ConstraintSet", "MetaTask", "State", "Observers"]
      site.pages << AllSchemasPage.new(site, site.source, 'json.html', site.data["schemas"], default_categories, {"All objects" => 'json-full.html'})
      site.pages << AllSchemasPage.new(site, site.source, 'json-full.html', site.data["schemas"], ["Eigen", "SpaceVecAlg", "RBDyn", "Tasks", "GUI"] + default_categories)
    end
  end

end
